/** Owns the fan controls, editable draft, validation, and controller readback. */
export function mountFanPanel({documentRef = document, call, runAction, isBusy = () => false, show = () => {}}) {
    const document = documentRef;
    const action = runAction;
    let fanSettingsDirty = false;
    let fanSettingsSubmissionInFlight = null;
    let fanSettingsBaseline = null;
    let fanSettingsLatest = null;
    let fanSettingsLatestRaw = null;
    let fanSettingsConflict = false;
    let fanSettingsReadbackMismatch = false;
    let fanSettingsReadbackMissing = false;
    let fanSettingsSaving = false;
    let fanSettingsSaveError = false;
    let fanSettingsSaved = false;
    let fanSettingsCanSave = false;
    let fanSettingsLegacyGpio = false;
    const FAN_SETTING_FIELDS = [
      ['#fan-start-temperature', 'start_temperature_c'],
      ['#fan-setting-target', 'target_temperature_c'],
      ['#fan-minimum-duty', 'minimum_duty_percent'],
      ['#fan-hysteresis', 'hysteresis_c'],
    ];
    function currentFanSettings() {
      const values = {};
      for (const [selector, key] of FAN_SETTING_FIELDS) {
        const input = document.querySelector(selector);
        if (input.disabled) continue;
        if (!input.value.trim() || !input.validity.valid || !Number.isFinite(input.valueAsNumber)) {
          return null;
        }
        values[key] = input.valueAsNumber;
      }
      return values;
    }
    function fanSettingsSnapshot(source) {
      if (!source) return null;
      const values = {};
      for (const [selector, key] of FAN_SETTING_FIELDS) {
        if (document.querySelector(selector).disabled) continue;
        if (source[key] == null || !Number.isFinite(Number(source[key]))) return null;
        values[key] = Number(source[key]);
      }
      return values;
    }
    function fanSettingsMatch(actual, expected) {
      if (!actual || !expected) return false;
      const actualKeys = Object.keys(actual).sort();
      const expectedKeys = Object.keys(expected).sort();
      return actualKeys.length === expectedKeys.length
        && actualKeys.every((key, index) => key === expectedKeys[index]
          && Number.isFinite(Number(actual[key])) && Number(actual[key]) === Number(expected[key]));
    }
    function syncFanSettings(settings) {
      for (const [selector, key] of FAN_SETTING_FIELDS) {
        const input = document.querySelector(selector);
        if (settings[key] == null || !Number.isFinite(Number(settings[key]))) continue;
        const nextValue = String(settings[key]);
        if (input.value !== nextValue) input.value = nextValue;
      }
      validateFanSettingsRelation();
    }
    function applyFanSettingsReadback(response, submitted) {
      fanSettingsSubmissionInFlight = null;
      const returnedFan = response?.fan;
      const returnedSettings = returnedFan?.settings || returnedFan;
      const actual = fanSettingsSnapshot(returnedSettings);
      fanSettingsSaveError = false;
      fanSettingsSaved = false;
      if (!actual) {
        fanSettingsReadbackMismatch = true;
        fanSettingsReadbackMissing = true;
        fanSettingsConflict = false;
        const current = currentFanSettings();
        fanSettingsDirty = !current || !fanSettingsLatest || !fanSettingsMatch(current, fanSettingsLatest);
        return;
      }

      const matchesRequest = fanSettingsMatch(actual, submitted);
      fanSettingsReadbackMissing = false;
      fanSettingsLatest = actual;
      fanSettingsLatestRaw = {...returnedSettings};
      fanSettingsBaseline = actual;
      const current = currentFanSettings();
      fanSettingsDirty = !current || !fanSettingsMatch(current, actual);
      fanSettingsConflict = fanSettingsDirty && !matchesRequest;
      fanSettingsReadbackMismatch = !matchesRequest;
      fanSettingsSaved = matchesRequest && !fanSettingsDirty;
      if (!fanSettingsDirty) syncFanSettings(returnedSettings);
    }
    function fanSettingsValidation() {
      const settings = currentFanSettings();
      if (!settings) return {valid: false, settings: null, message: '請填寫有效數值，並符合欄位範圍與步進。'};
      if (Object.hasOwn(settings, 'target_temperature_c')
        && settings.target_temperature_c < settings.start_temperature_c + 2) {
        return {valid: false, settings, message: '全速溫度需至少高於開始散熱 2°C。'};
      }
      return {valid: true, settings, message: ''};
    }
    function validateFanSettingsRelation() {
      const start = document.querySelector('#fan-start-temperature').valueAsNumber;
      const target = document.querySelector('#fan-setting-target');
      const invalid = Number.isFinite(start) && Number.isFinite(target.valueAsNumber)
        && target.valueAsNumber < start + 2;
      target.setAttribute('aria-invalid', String(invalid));
    }
    function updateFanSettingsControls() {
      const validation = fanSettingsValidation();
      const save = document.querySelector('#fan-save-settings');
      const restore = document.querySelector('#fan-restore-settings');
      const status = document.querySelector('#fan-settings-status');
      save.textContent = fanSettingsConflict ? '覆蓋並儲存'
        : fanSettingsReadbackMismatch && fanSettingsDirty ? '重試儲存' : '儲存變更';
      save.disabled = isBusy() || fanSettingsSaving || !fanSettingsCanSave || !fanSettingsDirty
        || !validation.valid;
      restore.disabled = isBusy() || fanSettingsSaving || !fanSettingsLatest
        || (!fanSettingsDirty && !fanSettingsConflict && !fanSettingsReadbackMismatch && !fanSettingsSaveError);

      let message = '設定與控制器同步。';
      let state = 'ok';
      if (fanSettingsSaving) {
        message = '正在儲存設定…';
        state = 'draft';
      } else if (fanSettingsSaveError) {
        message = '儲存失敗；草稿已保留，可以重試。';
        state = 'error';
      } else if (fanSettingsDirty && !validation.valid) {
        message = fanSettingsConflict
          ? `${validation.message}控制器設定也已變更；草稿仍保留。`
          : validation.message;
        state = 'error';
      } else if (fanSettingsReadbackMismatch) {
        message = fanSettingsReadbackMissing
          ? (fanSettingsDirty
            ? '尚未取得控制器回讀；草稿已保留，可以重試或還原。'
            : '尚未取得控制器回讀；可稍後重試或還原。')
          : fanSettingsDirty
            ? '控制器回讀值與送出不同；草稿已保留，可以重試或還原。'
            : '控制器回讀值與送出不同；欄位目前顯示控制器實際設定。';
        state = fanSettingsDirty ? 'conflict' : 'error';
      } else if (fanSettingsConflict) {
        message = '控制器設定已變更；草稿已保留，儲存會以草稿覆蓋目前設定。';
        state = 'conflict';
      } else if (fanSettingsDirty && !fanSettingsCanSave) {
        message = fanSettingsLegacyGpio
          ? '此控制器目前只支援開／關；草稿已保留，但不能儲存自動設定。'
          : '控制器未連線；草稿已保留，連線恢復後可儲存。';
        state = 'error';
      } else if (fanSettingsDirty) {
        message = '有尚未儲存的修改；即時更新不會覆蓋草稿。';
        state = 'draft';
      } else if (!fanSettingsLatest) {
        message = '讀取控制器設定中…';
        state = 'draft';
      } else if (!fanSettingsCanSave && fanSettingsLegacyGpio) {
        message = '此控制器目前只支援開／關；自動設定不能儲存。';
        state = 'error';
      } else if (!fanSettingsCanSave) {
        message = '控制器未連線；設定會保留。';
        state = 'error';
      } else if (fanSettingsSaved) {
        message = '設定已儲存並由控制器確認。';
      }
      if (status.textContent !== message) status.textContent = message;
      if (status.dataset.state !== state) status.dataset.state = state;
    }
    function renderFan(fan, hostTemperature = null) {
      const connected = fan && fan.output_configured === true;
      const mode = connected && ['auto', 'on', 'off'].includes(fan.mode) ? fan.mode : null;
      const legacyGpio = connected && fan.mode === 'gpio_controlled' && fan.software_controlled === true;
      const gpioOnOff = connected && fan.driver === 'gpio_on_off';
      const pwmOutput = connected && fan.driver === 'linux_pwm_sysfs';
      const labels = {auto: '自動', on: '全速', off: '關閉'};
      const state = document.querySelector('#fan-mode-state');
      state.textContent = mode ? labels[mode] : legacyGpio
        ? (fan.enabled ? 'GPIO 開' : 'GPIO 關') : (fan ? '未連線' : '狀態未確認');
      state.className = `status-pill ${mode === 'off' || (legacyGpio && !fan.enabled) ? 'off' : mode || legacyGpio ? 'on' : ''}`;
      const temperature = fan && fan.temperature_available && Number.isFinite(Number(fan.temperature_c))
        ? Number(fan.temperature_c)
        : hostTemperature != null && Number.isFinite(Number(hostTemperature))
          ? Number(hostTemperature) : null;
      document.querySelector('#fan-cpu-temperature').textContent =
        temperature === null ? '—' : `${temperature.toFixed(1)}°C`;
      document.querySelector('#fan-readout').dataset.capability = gpioOnOff ? 'gpio-on-off' : 'pwm';
      document.querySelector('#fan-settings').dataset.capability = gpioOnOff ? 'gpio-on-off' : 'pwm';
      document.querySelector('#fan-target-metric').hidden = gpioOnOff;
      document.querySelector('#fan-target-setting-row').hidden = !pwmOutput;
      document.querySelector('#fan-minimum-setting-row').hidden = !pwmOutput;
      document.querySelector('#fan-setting-target').disabled = !pwmOutput;
      document.querySelector('#fan-minimum-duty').disabled = !pwmOutput;
      document.querySelector('#fan-duty').textContent = legacyGpio || gpioOnOff
        ? (fan.enabled ? '開' : '關')
        : connected && Number.isFinite(Number(fan.duty_percent))
          ? `${Number(fan.duty_percent).toFixed(0)}%` : '—';
      const settings = fan?.settings || fan || {};
      const actualSettings = fanSettingsSnapshot(settings);
      if (actualSettings) {
        fanSettingsLatest = actualSettings;
        fanSettingsLatestRaw = {...settings};
        if (fanSettingsReadbackMissing && !fanSettingsSubmissionInFlight) {
          fanSettingsReadbackMissing = false;
          fanSettingsReadbackMismatch = false;
        }
        if (!fanSettingsSubmissionInFlight) {
          const current = currentFanSettings();
          if (!fanSettingsBaseline) {
            fanSettingsBaseline = actualSettings;
            if (!fanSettingsDirty) syncFanSettings(settings);
          } else if ((fanSettingsDirty || fanSettingsConflict || fanSettingsReadbackMismatch)
            && current && fanSettingsMatch(current, actualSettings)) {
            fanSettingsBaseline = actualSettings;
            fanSettingsDirty = false;
            fanSettingsConflict = false;
            fanSettingsSaveError = false;
            fanSettingsReadbackMismatch = false;
            fanSettingsSaved = false;
            syncFanSettings(settings);
          } else if (!fanSettingsDirty) {
            if (!fanSettingsMatch(actualSettings, fanSettingsBaseline)) fanSettingsSaved = false;
            fanSettingsBaseline = actualSettings;
            fanSettingsConflict = false;
            syncFanSettings(settings);
          } else if (fanSettingsMatch(actualSettings, fanSettingsBaseline)) {
            fanSettingsConflict = false;
          } else {
            fanSettingsConflict = true;
          }
        }
      }
      document.querySelector('#fan-target-temperature').textContent =
        Number.isFinite(Number(settings.target_temperature_c))
          ? `${Number(settings.target_temperature_c).toFixed(1).replace(/\.0$/, '')}°C` : '—';
      document.querySelector('#fan-target-label').textContent = gpioOnOff
        ? '高溫警戒溫度' : '自動全速溫度';
      document.querySelectorAll('[data-fan-mode]').forEach(button => {
        const selected = button.dataset.fanMode === mode;
        button.disabled = isBusy() || !connected || legacyGpio || selected;
        button.setAttribute('aria-pressed', String(selected));
      });
      fanSettingsCanSave = Boolean(connected && !legacyGpio);
      fanSettingsLegacyGpio = Boolean(legacyGpio);
      updateFanSettingsControls();
      const warning = document.querySelector('#fan-warning');
      const warningText = fan?.output_error
        ? '風扇控制器連線異常'
        : legacyGpio
          ? '目前只有開／關控制；自動溫控與變速尚未部署'
        : gpioOnOff && fan?.failsafe
          ? 'CPU 溫度讀取失敗，風扇已切換為開啟保護'
        : fan?.failsafe
          ? 'CPU 溫度暫時讀不到，已切換全速保護'
          : fan?.over_target
            ? (gpioOnOff ? 'CPU 溫度已達警戒點；風扇已開啟' : 'CPU 溫度已達全速設定值')
            : '';
      warning.textContent = warningText;
      warning.hidden = !warningText;
    }
    document.querySelectorAll('[data-fan-mode]').forEach(button => button.addEventListener('click', () => {
      const mode = button.dataset.fanMode;
      action(() => call('/api/fan/mode', {
        method: 'POST', body: JSON.stringify({mode})
      }), `風扇已切換為${{auto: '自動', on: '全速', off: '關閉'}[mode]}`);
    }));
    FAN_SETTING_FIELDS.forEach(([selector]) => {
      document.querySelector(selector).addEventListener('input', () => {
        validateFanSettingsRelation();
        fanSettingsSaveError = false;
        fanSettingsSaved = false;
        const current = currentFanSettings();
        const reference = fanSettingsSubmissionInFlight || fanSettingsLatest;
        fanSettingsDirty = !current || !reference || !fanSettingsMatch(current, reference);
        if (!fanSettingsSubmissionInFlight && !fanSettingsDirty) {
          fanSettingsBaseline = fanSettingsLatest;
          fanSettingsConflict = false;
          fanSettingsReadbackMismatch = false;
        }
        updateFanSettingsControls();
      });
    });
    document.querySelector('#fan-restore-settings').addEventListener('click', () => {
      if (!fanSettingsLatestRaw || fanSettingsSubmissionInFlight) return;
      syncFanSettings(fanSettingsLatestRaw);
      fanSettingsBaseline = fanSettingsLatest;
      fanSettingsDirty = false;
      fanSettingsConflict = false;
      fanSettingsReadbackMismatch = false;
      fanSettingsReadbackMissing = false;
      fanSettingsSaveError = false;
      fanSettingsSaved = false;
      updateFanSettingsControls();
    });
    document.querySelector('#fan-save-settings').addEventListener('click', () => {
      if (fanSettingsSaving || fanSettingsSubmissionInFlight) return;
      const validation = fanSettingsValidation();
      if (!validation.valid) {
        updateFanSettingsControls();
        show(validation.message);
        return;
      }
      const settings = {...validation.settings};
      fanSettingsSubmissionInFlight = settings;
      fanSettingsSaving = true;
      fanSettingsSaveError = false;
      fanSettingsReadbackMismatch = false;
      fanSettingsReadbackMissing = false;
      fanSettingsSaved = false;
      updateFanSettingsControls();
      action(async () => {
        try {
          const response = await call('/api/fan/settings', {
            method: 'POST', body: JSON.stringify(settings)
          });
          applyFanSettingsReadback(response, settings);
        } catch (error) {
          fanSettingsSubmissionInFlight = null;
          fanSettingsSaveError = true;
          const current = currentFanSettings();
          if (current && fanSettingsLatest && fanSettingsMatch(current, fanSettingsLatest)) {
            fanSettingsBaseline = fanSettingsLatest;
            fanSettingsDirty = false;
            fanSettingsConflict = false;
            fanSettingsReadbackMismatch = false;
            fanSettingsSaveError = false;
          } else if (current && fanSettingsLatest) {
            fanSettingsDirty = true;
            fanSettingsConflict = Boolean(fanSettingsBaseline
              && !fanSettingsMatch(fanSettingsLatest, fanSettingsBaseline));
          }
          throw error;
        }
      }, '風扇設定要求已送出').finally(() => {
        fanSettingsSubmissionInFlight = null;
        fanSettingsSaving = false;
        updateFanSettingsControls();
      });
    });
    return {render: renderFan, refreshControls: updateFanSettingsControls};
}
