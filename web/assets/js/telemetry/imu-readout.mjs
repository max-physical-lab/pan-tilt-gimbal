/** Live IMU readout fed by the panel's shared server-side stream. */
export function mountImuReadout(documentRef = document, now = () => Date.now()) {
  const samples = {gyro: [], accel: []};
  let lastSampleAt = null;
  let lastSource = null;
  let lastSequence = null;
  let dropped = 0;
  let streamConnected = false;
  let rates = {gyro: null, accel: null};
  const finiteVector = value => Array.isArray(value) && value.length === 3
    && value.every(item => typeof item === "number" && Number.isFinite(item));
  const format = (vector, digits) => finiteVector(vector) ? vector.map(item => item.toFixed(digits)).join(" / ") : "—";
  function estimateRate(history, timestamp) {
    history.push(timestamp);
    const cutoff = timestamp - 5000;
    while (history.length && history[0] < cutoff) history.shift();
    return history.length > 1 ? (history.length - 1) * 1000 / (history.at(-1) - history[0]) : null;
  }
  function status(text, active) {
    const element = documentRef.querySelector("#imu-stream-state");
    if (!element) return;
    element.textContent = text;
    element.className = `status-pill ${active ? "on" : "off"}`;
  }
  function accept(sample, stream = {connected: true}) {
    const time = now();
    const sameSource = sample.source_id === lastSource;
    if (!sameSource) {
      samples.gyro.length = 0;
      samples.accel.length = 0;
      lastSequence = null;
    }
    if (sameSource && Number.isInteger(lastSequence) && sample.sequence > lastSequence + 1) dropped += sample.sequence - lastSequence - 1;
    lastSource = sample.source_id;
    lastSequence = sample.sequence;
    lastSampleAt = time;
    const gyro = [sample.gyro_x_dps, sample.gyro_y_dps, sample.gyro_z_dps];
    const accel = [sample.accel_x_g, sample.accel_y_g, sample.accel_z_g];
    documentRef.querySelector("#imu-gyro").textContent = format(gyro, 2);
    documentRef.querySelector("#imu-accel").textContent = format(accel, 3);
    rates.gyro = estimateRate(samples.gyro, time);
    rates.accel = estimateRate(samples.accel, time);
    streamConnected = stream.connected === true;
    update();
  }
  function setConnection(connected) { streamConnected = connected === true; update(); }
  function update() {
    const age = lastSampleAt == null ? null : Math.max(0, now() - lastSampleAt);
    if (age != null && age <= 1500) {
      const rate = value => value == null ? "量測中" : `${value.toFixed(1)} Hz`;
      status(`共享串流 · 收到 ${rate(rates.gyro)}/${rate(rates.accel)} · 缺口 ${dropped}`, true);
      documentRef.querySelector("#imu-rate").textContent = `網頁收到 G/A ${rate(rates.gyro)}/${rate(rates.accel)}`;
    } else {
      documentRef.querySelector("#imu-gyro").textContent = "—";
      documentRef.querySelector("#imu-accel").textContent = "—";
      documentRef.querySelector("#imu-rate").textContent = "—";
      if (streamConnected && age == null) status("共享串流已連線，等待樣本", false);
      else status(streamConnected ? `樣本延遲 ${((age || 0) / 1000).toFixed(1)} 秒` : "共享串流重新連線中", false);
    }
  }
  return {accept, setConnection, update, getLastSampleAt: () => lastSampleAt};
}
