from __future__ import annotations

import base64
import hashlib
import json
from pathlib import Path
import re
import shlex
import shutil
import subprocess
from typing import Callable

import pytest

from tools.release import deploy_host_journal as deploy


ROOT = Path(__file__).parents[2]
CONF = (ROOT / deploy.CONF_ARTIFACT).read_bytes()
COMMIT = "a" * 40
MACHINE_ID = "0123456789abcdef0123456789abcdef"
VOLATILE = "# vendor\n[Journal]\nStorage=volatile\n"


def _release(content: bytes = CONF) -> tuple[str, dict[str, str], bytes]:
    hashes = {deploy.CONF_ARTIFACT: hashlib.sha256(content).hexdigest()}
    return deploy.release_identity(COMMIT, hashes), hashes, content


V1 = CONF.replace(b"200M", b"100M")
RID, HASHES, _ = _release()


def _completed(args: list[str], code: int = 0, out: str = "") -> subprocess.CompletedProcess[bytes]:
    return subprocess.CompletedProcess(args, code, out.encode(), b"")


class FakeHost:
    """A tmp-dir Lyra: real files for the drop-in, journal and backups; a scripted systemd around them."""

    def __init__(self, root: Path, monkeypatch: pytest.MonkeyPatch) -> None:
        self.root = root
        self.commands: list[list[str]] = []
        self.fail: set[str] = set()
        self.fail_once: set[str] = set()
        self.free = 20 << 30
        self.fd_store_max = "4224"
        self.gpio = "17: op dl pn | lo // GPIO17 = output"
        self.on_restart: Callable[[], None] | None = None
        self.restart_count = 0
        self.fail_restart_from: int | None = None
        self.units = {
            name: {
                "LoadState": "loaded",
                "ActiveState": "active",
                "MainPID": str(2000 + index),
                "UnitFileState": "enabled",
                "FragmentPath": f"/etc/systemd/system/{name}",
            }
            for index, name in enumerate(deploy.PRESERVED_SERVICES)
        }
        self.units[deploy.JOURNALD] = {
            "LoadState": "loaded",
            "ActiveState": "active",
            "MainPID": "300",
            "UnitFileState": "static",
            "FragmentPath": "/usr/lib/systemd/system/systemd-journald.service",
        }
        for directory in ("etc/systemd", "usr/lib/systemd/journald.conf.d", "run/systemd/journald.conf.d", "var/log", "var/backups", "run/lock"):
            (root / directory).mkdir(parents=True)
        self.main = root / "etc/systemd/journald.conf"
        self.main.write_text("[Journal]\n#Storage=auto\n#SystemMaxUse=\n")
        self.vendor = root / "usr/lib/systemd/journald.conf.d/40-rpi-volatile-storage.conf"
        self.vendor.write_text(VOLATILE)
        (root / "usr/lib/systemd/journald.conf.d/syslog.conf").write_text("[Journal]\nForwardToSyslog=yes\n")
        (root / "etc/machine-id").write_text(MACHINE_ID + "\n")
        self.run_dir = root / "run/systemd/journald.conf.d"
        for name, value in {
            "CONF_DIR": root / "etc/systemd/journald.conf.d",
            "CONF_PATH": root / "etc/systemd/journald.conf.d" / deploy.CONF_NAME,
            "VENDOR_VOLATILE_PATH": self.vendor,
            "JOURNAL_DIR": root / "var/log/journal",
            "MACHINE_ID_PATH": root / "etc/machine-id",
            "BACKUP_ROOT": root / "var/backups/pan-tilt-gimbal-host-journal",
            "LOCK_PATH": root / "run/lock/host-journal.lock",
        }.items():
            monkeypatch.setattr(deploy, name, value)
        monkeypatch.setattr(deploy, "_run", self.run)
        monkeypatch.setattr(deploy, "_host_is_lyra", lambda: True)
        monkeypatch.setattr(deploy, "_target_is_pi4", lambda: True)
        monkeypatch.setattr(deploy, "_privileged_execution_available", lambda: True)
        monkeypatch.setattr(deploy, "_journal_tools_available", lambda: True)
        monkeypatch.setattr(deploy, "_free_bytes", lambda: self.free)

    def installed(self) -> bytes | None:
        return deploy.CONF_PATH.read_bytes() if deploy.CONF_PATH.exists() else None

    def restarts(self) -> int:
        return sum(1 for command in self.commands if command[:2] == [deploy.SYSTEMCTL, "restart"])

    def mutating(self) -> list[list[str]]:
        quiet = (
            [deploy.SYSTEMCTL, "show"],
            [deploy.ANALYZE, "cat-config"],
            [deploy.PINCTRL, "get"],
            [deploy.JOURNALCTL, "--disk-usage"],
            [deploy.JOURNALCTL, "--list-boots"],
        )
        return [command for command in self.commands if not any(command[: len(prefix)] == prefix for prefix in quiet)]

    def _dropins(self) -> list[Path]:
        found: dict[str, Path] = {}
        for directory in (self.vendor.parent, self.run_dir, deploy.CONF_DIR):  # later directories shadow earlier names
            for path in sorted(directory.glob("*.conf")) if directory.is_dir() else []:
                found[path.name] = path
        return [found[name] for name in sorted(found)]

    def cat_config(self) -> str:
        return "\n".join(f"# {path}\n{path.read_text()}" for path in [self.main, *self._dropins()])

    def effective_storage(self) -> str:
        value = "auto"
        for path in self._dropins():
            for line in path.read_text().splitlines():
                if line.startswith("Storage="):
                    value = line.partition("=")[2]
        return value

    def _failing(self, key: str) -> bool:
        if key in self.fail_once:
            self.fail_once.discard(key)
            return True
        return key in self.fail

    def run(self, args: list[str], *, timeout: float = 15.0, input_bytes: bytes | None = None):
        self.commands.append(list(args))
        if args[:2] == [deploy.SYSTEMCTL, "show"]:
            unit = self.units.get(args[2], {"LoadState": "not-found", "ActiveState": "inactive", "MainPID": "0"})
            names = [args[index + 1] for index, part in enumerate(args) if part == "-p"]
            values = dict(unit, FileDescriptorStoreMax=self.fd_store_max)
            return _completed(args, out="".join(f"{name}={values.get(name, '')}\n" for name in names))
        if args == [deploy.SYSTEMCTL, "restart", deploy.JOURNALD]:
            self.restart_count += 1
            if self._failing("restart") or (self.fail_restart_from and self.restart_count >= self.fail_restart_from):
                return _completed(args, 1)
            self.units[deploy.JOURNALD]["MainPID"] = str(int(self.units[deploy.JOURNALD]["MainPID"]) + 1)
            if self.on_restart:
                self.on_restart()
            return _completed(args)
        if args[0] == deploy.SYSTEMCTL:
            raise AssertionError(f"only journald may be restarted, got {args}")
        if args[:2] == [deploy.ANALYZE, "cat-config"]:
            return _completed(args, out=self.cat_config())
        if args == deploy.TMPFILES_COMMAND:
            if self._failing("tmpfiles"):
                return _completed(args, 1)
            (deploy.JOURNAL_DIR / MACHINE_ID).mkdir(parents=True, exist_ok=True)
            return _completed(args)
        if args == [deploy.JOURNALCTL, "--flush"]:
            if self._failing("flush"):
                return _completed(args, 1)
            machine = deploy.JOURNAL_DIR / MACHINE_ID
            if self.effective_storage() == "persistent" and machine.is_dir():
                (machine / "system.journal").write_bytes(b"LPKSHHRH" * 8)
            return _completed(args)
        if args == [deploy.JOURNALCTL, "--disk-usage"]:
            return _completed(args, out="Archived and active journals take up 8.0M in the file system.\n")
        if args[:2] == [deploy.JOURNALCTL, "--list-boots"]:
            return _completed(args, out="IDX BOOT ID FIRST ENTRY LAST ENTRY\n  0 abc Mon Tue\n")
        if args == [deploy.PINCTRL, "get", "17"]:
            return _completed(args, 0 if self.gpio else 1, self.gpio)
        raise AssertionError(f"unexpected command: {args}")


@pytest.fixture
def host(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> FakeHost:
    return FakeHost(tmp_path, monkeypatch)


def _apply(host: FakeHost, content: bytes = CONF) -> dict:
    rid, hashes, _ = _release(content)
    return deploy._run_apply(rid, COMMIT, hashes, content)


def _failed_checks(host: FakeHost, content: bytes = CONF) -> set[str]:
    checks, _state = deploy._preflight_checks(content)
    return {name for name, value in checks.items() if not value}


# ---- artifact, identity and policy -------------------------------------------------------------


def test_repo_drop_in_is_the_decided_persistent_policy() -> None:
    assert deploy._parse_directives(CONF) == {
        "Storage": "persistent",
        "SystemMaxUse": "200M",
        "SystemKeepFree": "4G",
        "SystemMaxFileSize": "16M",
        "MaxRetentionSec": "14day",
        "Compress": "yes",
    }
    assert deploy._candidate_policy(CONF) == {
        "max_use": 200 << 20,
        "keep_free": 4 << 30,
        "max_file": 16 << 20,
        "retention": 14 * 86400,
    }
    assert CONF.endswith(b"\n") and CONF.isascii()


@pytest.mark.parametrize(
    "mutate",
    [
        lambda text: text.replace("Storage=persistent", "Storage=volatile"),
        lambda text: text.replace("Storage=persistent", "Storage=auto"),
        lambda text: text.replace("Compress=yes", "Compress=no"),
        lambda text: text + "ForwardToSyslog=no\n",
        lambda text: text + "Storage=persistent\n",
        lambda text: text.replace("[Journal]", "[Other]"),
        lambda text: text.replace("[Journal]\n", ""),
        lambda text: text.replace("SystemMaxUse=200M\n", ""),
        lambda text: text.replace("200M", "10G"),
        lambda text: text.replace("200M", "8M"),
        lambda text: text.replace("SystemKeepFree=4G", "SystemKeepFree=512M"),
        lambda text: text.replace("SystemKeepFree=4G", "SystemKeepFree=20G"),
        lambda text: text.replace("SystemMaxFileSize=16M", "SystemMaxFileSize=300M"),
        lambda text: text.replace("14day", "1year"),
        lambda text: text.replace("14day", "0day"),
        lambda text: text.replace("14day", "400day"),
        lambda text: text.replace("200M", "200 M"),
    ],
)
def test_policy_parser_rejects_anything_that_is_not_the_bounded_persistent_policy(
    mutate: Callable[[str], str],
) -> None:
    assert deploy._candidate_policy(mutate(CONF.decode()).encode()) is None


def test_policy_parser_rejects_binary_content() -> None:
    assert deploy._candidate_policy(b"\xff\xfe" + CONF) is None


def test_artifact_arguments_and_release_identity_are_exact() -> None:
    sha = HASHES[deploy.CONF_ARTIFACT]
    assert deploy._parse_artifacts([f"{deploy.CONF_ARTIFACT}={sha}"]) == HASHES
    for bad in ([], [f"other.conf={sha}"], [f"{deploy.CONF_ARTIFACT}=zz"], [f"{deploy.CONF_ARTIFACT}={sha}"] * 2):
        with pytest.raises(deploy.DeployError):
            deploy._parse_artifacts(bad)
    expected = hashlib.sha256(f"source_commit={COMMIT}\n{deploy.CONF_ARTIFACT}={sha}\n".encode()).hexdigest()
    assert deploy.release_identity(COMMIT, HASHES) == expected
    with pytest.raises(deploy.DeployError):
        deploy.release_identity("main", HASHES)
    with pytest.raises(deploy.DeployError):
        deploy.release_identity(COMMIT, {})


def test_preserved_services_cover_every_repo_service_unit_by_its_live_name() -> None:
    repo_units = {path.name for path in (ROOT / "deploy/units").glob("pan-tilt-gimbal-*.service")}
    covered = set(deploy.PRESERVED_SERVICES)
    # the gpio safe-off oneshot and the two watchdog services still carry their p900- names on Lyra
    assert repo_units - covered == {
        "pan-tilt-gimbal-gpio-safe-off.service",
        "pan-tilt-gimbal-network-watchdog.service",
        "pan-tilt-gimbal-tailscale-watchdog.service",
    }
    assert {"p900-gpio-safe-off.service", "p900-network-watchdog.timer", "p900-tailscale-watchdog.timer"} <= covered
    assert deploy.JOURNALD not in covered


# ---- config search ------------------------------------------------------------------------------


def test_cat_config_parsing_and_effective_values(host: FakeHost) -> None:
    files = deploy._config_search()
    assert files is not None
    assert [Path(path).name for path, _values in files] == ["journald.conf", "40-rpi-volatile-storage.conf", "syslog.conf"]
    assert deploy._effective(files, "Storage") == ("volatile", str(host.vendor))
    deploy.CONF_DIR.mkdir()
    deploy._atomic_install(deploy.CONF_PATH, CONF)
    files = deploy._config_search()
    assert deploy._effective(files, "Storage") == ("persistent", str(deploy.CONF_PATH))
    assert deploy._effective(files, "SystemMaxUse") == ("200M", str(deploy.CONF_PATH))
    assert deploy._effective(files, "ForwardToSyslog")[0] == "yes"


LYRA_CAT_CONFIG = """\
# /etc/systemd/journald.conf
#  This file is part of systemd.
#
# Entries in this file show the compile time defaults. Local configuration
# should be created by either modifying this file (or a copy of it placed in
# /etc/ if the original file is shipped in /usr/), or by creating "drop-ins" in
# the /etc/systemd/journald.conf.d/ directory.
#
# See journald.conf(5) for details.

[Journal]
#Storage=auto
#Compress=yes
#SystemMaxUse=
#ReadKMsg=yes
#Audit=yes

# /usr/lib/systemd/journald.conf.d/40-rpi-volatile-storage.conf
[Journal]
Storage=volatile

# /usr/lib/systemd/journald.conf.d/syslog.conf
# Undo upstream commit 46b131574fdd7d77 for now. For details see
#  http://lists.freedesktop.org/archives/systemd-devel/2014-November/025550.html

[Journal]
ForwardToSyslog=yes
"""


def test_cat_config_parser_reads_real_lyra_output_and_ignores_comment_lookalikes() -> None:
    files = deploy._parse_cat_config(LYRA_CAT_CONFIG)
    assert files == [
        ("/etc/systemd/journald.conf", {}),
        ("/usr/lib/systemd/journald.conf.d/40-rpi-volatile-storage.conf", {"Storage": "volatile"}),
        ("/usr/lib/systemd/journald.conf.d/syslog.conf", {"ForwardToSyslog": "yes"}),
    ]
    assert deploy._effective(files, "Storage") == ("volatile", files[1][0])
    assert deploy._no_later_override(files)
    installed = LYRA_CAT_CONFIG.replace(
        "# /usr/lib/systemd/journald.conf.d/syslog.conf",
        f"# /etc/systemd/journald.conf.d/{deploy.CONF_NAME}\n{CONF.decode()}\n# /usr/lib/systemd/journald.conf.d/syslog.conf",
    )
    files = deploy._parse_cat_config(installed)
    assert deploy._effective(files, "Storage") == ("persistent", f"/etc/systemd/journald.conf.d/{deploy.CONF_NAME}")
    assert deploy._effective(files, "SystemMaxUse")[0] == "200M"


def test_cat_config_search_failure_is_not_a_pass(host: FakeHost, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(deploy, "_run", lambda args, **kwargs: _completed(args, 1))
    assert deploy._config_search() is None
    assert deploy._parse_cat_config("not a config") == []


def _files(*entries: tuple[str, dict[str, str]]) -> list[tuple[str, dict[str, str]]]:
    return [(path, values) for path, values in entries]


def test_later_dropins_and_twins_count_as_overrides_but_unrelated_ones_do_not(host: FakeHost) -> None:
    ours = str(deploy.CONF_PATH)
    d = "/etc/systemd/journald.conf.d"
    assert deploy._no_later_override(_files(("/etc/systemd/journald.conf", {"Storage": "auto"}), (ours, {"Storage": "persistent"})))
    # the vendor syslog.conf sorts after 50- but only forwards to syslog
    assert deploy._no_later_override(_files((ours, {"Storage": "persistent"}), ("/usr/lib/systemd/journald.conf.d/syslog.conf", {"ForwardToSyslog": "yes"})))
    # a later drop-in that sets one of our keys wins over us
    assert not deploy._no_later_override(_files((ours, {"Storage": "persistent"}), (f"{d}/60-site.conf", {"SystemMaxUse": "1G"})))
    assert not deploy._no_later_override(_files((ours, {}), ("/run/systemd/journald.conf.d/99-x.conf", {"Storage": "volatile"})))
    # an earlier one is overridden by us
    assert deploy._no_later_override(_files((f"{d}/10-site.conf", {"Storage": "volatile"}), (ours, {"Storage": "persistent"})))
    # a file of our name from another directory is an unrecognised twin
    assert not deploy._no_later_override(_files(("/run/systemd/journald.conf.d/" + deploy.CONF_NAME, {"Storage": "auto"})))


# ---- preflight ----------------------------------------------------------------------------------


def test_preflight_passes_on_the_stock_volatile_host(host: FakeHost) -> None:
    checks, state = deploy._preflight_checks(CONF)
    assert set(checks) == deploy.PREFLIGHT_CHECKS
    assert all(checks.values()), {name for name, value in checks.items() if not value}
    assert state["effective_storage_before"] == ("volatile", str(host.vendor))
    assert state["required_free_bytes"] == (4 << 30) + (200 << 20)
    assert deploy._run_preflight(CONF)["passed"] is True
    assert host.mutating() == []


def _write_conf(host: FakeHost, content: bytes, mode: int = 0o644) -> None:
    deploy.CONF_DIR.mkdir(exist_ok=True)
    deploy.CONF_PATH.write_bytes(content)
    deploy.CONF_PATH.chmod(mode)


def _symlink_conf(host: FakeHost) -> None:
    deploy.CONF_DIR.mkdir()
    victim = host.root / "victim"
    victim.write_bytes(CONF)
    deploy.CONF_PATH.symlink_to(victim)


def _journal_symlink(host: FakeHost) -> None:
    (host.root / "elsewhere").mkdir()
    deploy.JOURNAL_DIR.symlink_to(host.root / "elsewhere")


def _lock_symlink(host: FakeHost) -> None:
    (host.root / "target").write_text("")
    deploy.LOCK_PATH.symlink_to(host.root / "target")


def _later_override(host: FakeHost) -> None:
    host.run_dir.joinpath("99-site.conf").write_text("[Journal]\nSystemMaxUse=1G\n")


def _unit_state(host: FakeHost, name: str, **values: str) -> None:
    host.units[name].update(values)


@pytest.mark.parametrize(
    ("name", "arrange", "failing"),
    [
        ("foreign file", lambda h: _write_conf(h, b"[Journal]\nStorage=none\n"), "config_is_absent_or_from_a_release"),
        ("edited release file", lambda h: _write_conf(h, CONF + b"# edited\n"), "config_is_absent_or_from_a_release"),
        ("wrong mode", lambda h: _write_conf(h, CONF, 0o600), "config_is_absent_or_from_a_release"),
        ("symlink at target", _symlink_conf, "config_is_absent_or_from_a_release"),
        ("low disk", lambda h: setattr(h, "free", (4 << 30) + (200 << 20) - 1), "free_space_covers_policy"),
        ("vendor file changed", lambda h: h.vendor.write_text("[Journal]\nStorage=volatile\nRuntimeMaxUse=1M\n"), "vendor_volatile_file_as_expected"),
        ("vendor file persistent", lambda h: h.vendor.write_text("[Journal]\nStorage=persistent\n"), "vendor_volatile_file_as_expected"),
        ("journald inactive", lambda h: _unit_state(h, deploy.JOURNALD, ActiveState="failed", MainPID="0"), "journald_active"),
        ("no fd store", lambda h: setattr(h, "fd_store_max", "0"), "journald_keeps_stdout_streams"),
        ("later override", _later_override, "no_later_dropin_overrides_policy"),
        ("gpio unreadable", lambda h: setattr(h, "gpio", ""), "gpio17_state_is_readable"),
        ("journal dir is a symlink", _journal_symlink, "journal_directory_is_safe"),
        ("conf dir group-writable", lambda h: (deploy.CONF_DIR.mkdir(), deploy.CONF_DIR.chmod(0o775)), "config_dir_is_safe"),
        ("backup root writable", lambda h: (deploy.BACKUP_ROOT.mkdir(), deploy.BACKUP_ROOT.chmod(0o777)), "backup_root_is_safe"),
        ("unit failed to load", lambda h: _unit_state(h, "pan-tilt-gimbal-api.service", LoadState="error"), "preserved_services_are_readable"),
    ],
)
def test_preflight_refuses(host: FakeHost, name: str, arrange: Callable[[FakeHost], None], failing: str) -> None:
    arrange(host)
    assert failing in _failed_checks(host)
    with pytest.raises(deploy.DeployError, match="preflight failed"):
        _apply(host)
    assert host.mutating() == []
    assert not (deploy.BACKUP_ROOT.exists() and any(deploy.BACKUP_ROOT.iterdir()))


def test_a_symlinked_release_lock_is_refused_before_anything_changes(host: FakeHost) -> None:
    _lock_symlink(host)
    assert "release_lock_path_is_safe" in _failed_checks(host)
    with pytest.raises(deploy.DeployError, match="release lock"):
        _apply(host)
    assert host.mutating() == [] and host.installed() is None


@pytest.mark.parametrize(
    ("patched", "failing"),
    [
        ("_host_is_lyra", "host_is_lyra"),
        ("_target_is_pi4", "target_is_pi4"),
        ("_privileged_execution_available", "privileged_execution_available"),
        ("_journal_tools_available", "journal_tools_available"),
    ],
)
def test_preflight_refuses_the_wrong_host_or_privilege(
    host: FakeHost, monkeypatch: pytest.MonkeyPatch, patched: str, failing: str
) -> None:
    monkeypatch.setattr(deploy, patched, lambda: False)
    assert _failed_checks(host) == {failing}
    assert deploy._run_preflight(CONF)["passed"] is False


def test_preflight_free_space_boundary_and_invalid_candidate(host: FakeHost) -> None:
    host.free = (4 << 30) + (200 << 20)
    assert _failed_checks(host) == set()
    assert {"candidate_policy_is_valid", "free_space_covers_policy"} <= _failed_checks(host, CONF.replace(b"persistent", b"volatile"))


def test_preflight_accepts_a_byte_identical_file_and_an_earlier_release_file(host: FakeHost) -> None:
    _write_conf(host, CONF)
    assert _failed_checks(host) == set()
    deploy.CONF_PATH.unlink()
    _apply(host, V1)
    assert deploy.CONF_PATH.read_bytes() == V1
    assert _failed_checks(host) == set()  # V1 is in the backup history even though the candidate is CONF


def test_preflight_refuses_a_file_whose_history_record_was_tampered_with(host: FakeHost) -> None:
    _apply(host, V1)
    record = next(deploy.BACKUP_ROOT.iterdir()) / "state.json"
    value = json.loads(record.read_text())
    value["deployed_sha256"] = "0" * 64  # seal no longer matches
    record.write_text(json.dumps(value))
    assert "config_is_absent_or_from_a_release" in _failed_checks(host)


# ---- apply --------------------------------------------------------------------------------------


def test_apply_installs_activates_and_touches_only_journald(host: FakeHost) -> None:
    before = {name: dict(unit) for name, unit in host.units.items() if name != deploy.JOURNALD}
    result = _apply(host)
    assert result["status"] == "success" and result["rollback_supported"] is True
    assert result["reboot_performed"] is False and result["journald_restarted"] is True
    assert result["gpio17_or_can_commands_sent"] is False
    assert set(result["checks"]) == deploy.RUNTIME_CHECKS and all(result["checks"].values())
    assert host.installed() == CONF
    info = deploy.CONF_PATH.stat()
    assert oct(info.st_mode & 0o777) == "0o644"
    assert oct(deploy.CONF_DIR.stat().st_mode & 0o777) == "0o755"
    # tmpfiles, restart, flush, tmpfiles: nothing else mutates, and only journald is ever restarted
    assert host.mutating() == [
        deploy.TMPFILES_COMMAND,
        [deploy.SYSTEMCTL, "restart", deploy.JOURNALD],
        [deploy.JOURNALCTL, "--flush"],
        deploy.TMPFILES_COMMAND,
    ]
    assert {name: unit for name, unit in host.units.items() if name != deploy.JOURNALD} == before
    assert (deploy.JOURNAL_DIR / MACHINE_ID / "system.journal").stat().st_size > 0
    assert host.effective_storage() == "persistent"
    backup = Path(result["backup_directory"])
    assert backup.parent == deploy.BACKUP_ROOT and backup.name.endswith(RID[:12])
    state = json.loads((backup / "state.json").read_text())
    assert deploy._verify_seal(state) and state["conf_before"] == {"present": False}
    assert state["deployed_sha256"] == HASHES[deploy.CONF_ARTIFACT] and state["conf_dir_existed"] is False
    assert oct((backup / "state.json").stat().st_mode & 0o777) == "0o600"
    assert not [path for path in deploy.CONF_DIR.iterdir() if path.name != deploy.CONF_NAME]


def _age(path: str) -> Path:
    """Backup directories are named to the second; move one back so a second apply of the same release gets its own."""
    directory = Path(path)
    older = directory.with_name(f"20200101T000000Z-{directory.name.split('-')[1]}")
    directory.rename(older)
    return older


def test_apply_is_idempotent_and_keeps_every_backup(host: FakeHost) -> None:
    first = _apply(host)
    _age(first["backup_directory"])
    second = _apply(host)
    assert second["status"] == "success" and host.installed() == CONF
    assert len(list(deploy.BACKUP_ROOT.iterdir())) == 2
    newest = json.loads((Path(second["backup_directory"]) / "state.json").read_text())
    assert newest["conf_before"] == {"present": True, "sha256": HASHES[deploy.CONF_ARTIFACT]}
    checks, state = deploy._runtime_checks(RID, HASHES)
    assert all(checks.values()) and state["backup_directory"] == second["backup_directory"]


def test_a_second_apply_within_the_same_second_is_refused_not_overwritten(host: FakeHost) -> None:
    first = _apply(host)
    with pytest.raises(deploy.DeployError, match="already taken"):
        _apply(host)
    assert (Path(first["backup_directory"]) / "state.json").exists() and host.installed() == CONF


@pytest.mark.parametrize("failure", ["flush", "tmpfiles", "restart"])
def test_apply_failure_restores_the_absent_state_and_removes_the_new_directory(host: FakeHost, failure: str) -> None:
    host.fail_once.add(failure)
    with pytest.raises(deploy.DeployError, match="previous drop-in state was restored"):
        _apply(host)
    assert host.installed() is None and not deploy.CONF_DIR.exists()
    assert host.effective_storage() == "volatile"


def test_apply_failure_restores_the_previous_release_file(host: FakeHost) -> None:
    _apply(host, V1)
    host.fail_once.add("flush")
    with pytest.raises(deploy.DeployError, match="previous drop-in state was restored"):
        _apply(host)
    assert host.installed() == V1 and deploy.CONF_DIR.is_dir()


def test_apply_fails_and_restores_when_a_pan_tilt_service_changes_pid(host: FakeHost) -> None:
    host.on_restart = lambda: host.units["pan-tilt-gimbal-api.service"].update(MainPID="9999")
    with pytest.raises(deploy.DeployError, match="previous drop-in state was restored"):
        _apply(host)
    assert host.installed() is None
    assert host.units["pan-tilt-gimbal-api.service"]["MainPID"] == "9999"  # the fake never touches services itself


def test_apply_fails_and_restores_when_gpio17_changes(host: FakeHost) -> None:
    def flip() -> None:
        host.gpio = "17: op dh pn | hi // GPIO17 = output"

    host.on_restart = flip
    with pytest.raises(deploy.DeployError, match="GPIO17 changed"):
        _apply(host)
    assert host.installed() is None


def test_apply_reports_an_incomplete_automatic_rollback(host: FakeHost) -> None:
    host.fail_once.add("flush")
    host.fail_restart_from = 2  # the restart that activates succeeds, the one that restores does not
    with pytest.raises(deploy.DeployError, match="automatic rollback incomplete"):
        _apply(host)
    assert host.installed() is None


def test_apply_serialises_on_the_release_lock(host: FakeHost) -> None:
    with deploy._release_lock():
        with pytest.raises(deploy.DeployError, match="another host-journal operation"):
            _apply(host)
    assert host.installed() is None and host.mutating() == []


# ---- verify -------------------------------------------------------------------------------------


def test_verify_passes_after_apply_and_ignores_service_pid_changes(host: FakeHost) -> None:
    _apply(host)
    host.units["pan-tilt-gimbal-api.service"]["MainPID"] = "4242"  # a later release restarted it: not our business
    checks, state = deploy._runtime_checks(RID, HASHES)
    assert set(checks) == deploy.RUNTIME_CHECKS and all(checks.values())
    assert state["effective_storage"] == "persistent" and state["machine_directory"].endswith(MACHINE_ID)
    assert state["boots_listed"] == 1 and "take up" in state["disk_usage"]


@pytest.mark.parametrize(
    ("name", "arrange", "failing"),
    [
        ("file edited", lambda h: deploy.CONF_PATH.write_bytes(CONF + b"# x\n"), "config_hash_matches"),
        ("file removed", lambda h: deploy.CONF_PATH.unlink(), "config_installed"),
        ("wrong mode", lambda h: deploy.CONF_PATH.chmod(0o666), "config_ownership_and_mode"),
        ("service stopped", lambda h: _unit_state(h, "pan-tilt-gimbal-panel.service", ActiveState="failed"), "preserved_services_unchanged"),
        ("service disabled", lambda h: _unit_state(h, "pan-tilt-gimbal-api.service", UnitFileState="disabled"), "preserved_services_unchanged"),
        ("journal file gone", lambda h: (deploy.JOURNAL_DIR / MACHINE_ID / "system.journal").unlink(), "persistent_journal_file_written"),
        ("journal dir gone", lambda h: shutil.rmtree(deploy.JOURNAL_DIR), "persistent_journal_directory_present"),
        ("later override", _later_override, "no_later_dropin_overrides_policy"),
        ("journald down", lambda h: _unit_state(h, deploy.JOURNALD, ActiveState="inactive"), "journald_active"),
        ("gpio unreadable", lambda h: setattr(h, "gpio", ""), "gpio17_state_is_readable"),
    ],
)
def test_verify_detects_drift(host: FakeHost, name: str, arrange: Callable[[FakeHost], None], failing: str) -> None:
    _apply(host)
    arrange(host)
    checks, _state = deploy._runtime_checks(RID, HASHES)
    assert not checks[failing], name


def test_verify_detects_a_policy_key_overridden_by_a_later_dropin(host: FakeHost) -> None:
    _apply(host)
    _later_override(host)
    checks, _state = deploy._runtime_checks(RID, HASHES)
    assert not checks["effective_policy_matches_config"] and not checks["no_later_dropin_overrides_policy"]


def test_verify_without_a_backup_cannot_prove_services_unchanged(host: FakeHost) -> None:
    _apply(host)
    for path in deploy.BACKUP_ROOT.iterdir():
        (path / "state.json").unlink()
    checks, state = deploy._runtime_checks(RID, HASHES)
    assert not checks["preserved_services_unchanged"] and state["backup_directory"] is None


# ---- rollback -----------------------------------------------------------------------------------


def test_rollback_deletes_the_file_restarts_journald_and_leaves_the_written_journal(host: FakeHost) -> None:
    applied = _apply(host)
    host.commands.clear()
    result = deploy._run_rollback(RID, applied["backup_directory"])
    assert result["status"] == "rolled_back" and result["config_restored"] is True and result["journald_restarted"] is True
    assert result["persistent_journal_files_left_in_place"] is True and result["pan_tilt_services_unchanged"] is True
    assert result["gpio17_or_can_commands_sent"] is False
    assert set(result["checks"]) == {
        "previous_file_state_restored",
        "journald_active",
        "config_search_matches_previous_state",
        "preserved_services_unchanged",
        "gpio17_unchanged",
    }
    assert all(result["checks"].values())
    assert host.installed() is None and not deploy.CONF_DIR.exists()
    assert host.effective_storage() == "volatile"
    assert (deploy.JOURNAL_DIR / MACHINE_ID / "system.journal").stat().st_size > 0  # earlier boots stay readable
    assert [c for c in host.mutating() if c[0] == deploy.SYSTEMCTL] == [[deploy.SYSTEMCTL, "restart", deploy.JOURNALD]]


def test_rollback_keeps_a_conf_dir_that_existed_before_the_release(host: FakeHost) -> None:
    deploy.CONF_DIR.mkdir()
    applied = _apply(host)
    deploy._run_rollback(RID, applied["backup_directory"])
    assert deploy.CONF_DIR.is_dir() and host.installed() is None


def test_rollback_to_the_previous_release_file(host: FakeHost) -> None:
    _apply(host, V1)
    second = _apply(host)
    result = deploy._run_rollback(RID, second["backup_directory"])
    assert result["status"] == "rolled_back" and host.installed() == V1 and deploy.CONF_DIR.is_dir()
    assert all(result["checks"].values()) and host.effective_storage() == "persistent"


def test_rollback_of_a_reapplied_release_uses_the_receipt_it_is_given(host: FakeHost) -> None:
    first = _apply(host)
    first_directory = _age(first["backup_directory"])
    _apply(host)
    deploy._run_rollback(RID, str(first_directory))
    assert host.installed() is None


@pytest.mark.parametrize(
    "tamper",
    [
        lambda c: deploy.CONF_PATH.write_bytes(c + b"# hand edit\n"),
        lambda c: deploy.CONF_PATH.write_bytes(b""),
        lambda c: deploy.CONF_PATH.chmod(0o664),
    ],
)
def test_rollback_refuses_a_modified_file_and_changes_nothing(host: FakeHost, tamper: Callable[[bytes], None]) -> None:
    applied = _apply(host)
    tamper(CONF)
    snapshot = deploy.CONF_PATH.read_bytes()
    host.commands.clear()
    with pytest.raises(deploy.DeployError, match="no longer byte-identical"):
        deploy._run_rollback(RID, applied["backup_directory"])
    assert deploy.CONF_PATH.read_bytes() == snapshot
    assert host.mutating() == []


def test_rollback_refuses_when_the_file_was_already_removed(host: FakeHost) -> None:
    applied = _apply(host)
    deploy.CONF_PATH.unlink()
    with pytest.raises(deploy.DeployError, match="no longer byte-identical"):
        deploy._run_rollback(RID, applied["backup_directory"])


def test_rollback_validates_the_whole_backup_before_any_live_change(host: FakeHost) -> None:
    _apply(host, V1)
    applied = _apply(host)
    directory = Path(applied["backup_directory"])
    (directory / "conf-before").write_bytes(b"[Journal]\nStorage=none\n")  # recorded hash no longer matches
    with pytest.raises(deploy.DeployError, match="does not match its recorded hash"):
        deploy._run_rollback(RID, str(directory))
    assert host.installed() == CONF and host.restarts() == 2


def test_rollback_rejects_an_unapproved_or_foreign_backup(host: FakeHost, tmp_path: Path) -> None:
    applied = _apply(host)
    directory = Path(applied["backup_directory"])
    state = json.loads((directory / "state.json").read_text())
    with pytest.raises(deploy.DeployError, match="not an approved"):
        deploy._run_rollback("f" * 64, str(directory))
    (tmp_path / directory.name).mkdir(mode=0o700)
    with pytest.raises(deploy.DeployError, match="not an approved"):
        deploy._run_rollback(RID, str(tmp_path / directory.name))
    with pytest.raises(deploy.DeployError, match="unavailable"):
        deploy._run_rollback(RID, str(deploy.BACKUP_ROOT / f"20200101T000000Z-{RID[:12]}"))
    state["deployed_sha256"] = "0" * 64
    (directory / "state.json").write_text(json.dumps(state))
    with pytest.raises(deploy.DeployError, match="integrity check failed"):
        deploy._run_rollback(RID, str(directory))
    assert host.installed() == CONF


def test_rollback_that_cannot_restart_journald_puts_the_active_file_back(host: FakeHost) -> None:
    applied = _apply(host)
    host.fail_once.add("restart")
    with pytest.raises(deploy.DeployError, match="the active drop-in was restored"):
        deploy._run_rollback(RID, applied["backup_directory"])
    assert host.installed() == CONF and host.effective_storage() == "persistent"


def test_rollback_leaves_pan_tilt_services_alone_even_when_one_changed_during_it(host: FakeHost) -> None:
    applied = _apply(host)
    host.on_restart = lambda: host.units["pan-tilt-gimbal-api.service"].update(MainPID="9999")
    with pytest.raises(deploy.DeployError, match="the active drop-in was restored"):
        deploy._run_rollback(RID, applied["backup_directory"])
    assert host.installed() == CONF


def test_put_conf_never_overwrites_a_concurrent_foreign_edit(host: FakeHost) -> None:
    _write_conf(host, b"[Journal]\nStorage=none\n")
    with pytest.raises(deploy.DeployError, match="changed concurrently"):
        deploy._put_conf(None, {hashlib.sha256(CONF).hexdigest()})
    assert host.installed() == b"[Journal]\nStorage=none\n" and host.restarts() == 0


# ---- filesystem primitives ----------------------------------------------------------------------


def test_atomic_install_replaces_a_symlink_without_following_it(tmp_path: Path) -> None:
    directory = tmp_path / "d"
    directory.mkdir()
    victim = tmp_path / "victim"
    victim.write_bytes(b"keep")
    (directory / "f.conf").symlink_to(victim)
    deploy._atomic_install(directory / "f.conf", b"new")
    assert victim.read_bytes() == b"keep"
    assert (directory / "f.conf").read_bytes() == b"new" and not (directory / "f.conf").is_symlink()
    assert [path.name for path in directory.iterdir()] == ["f.conf"]


def test_atomic_install_refuses_a_symlinked_or_writable_parent(tmp_path: Path) -> None:
    real = tmp_path / "real"
    real.mkdir()
    (tmp_path / "link").symlink_to(real)
    with pytest.raises(deploy.DeployError, match="unavailable"):
        deploy._atomic_install(tmp_path / "link" / "f.conf", b"x")
    real.chmod(0o777)
    with pytest.raises(deploy.DeployError, match="unsafe"):
        deploy._atomic_install(real / "f.conf", b"x")
    assert list(real.iterdir()) == []


def test_read_regular_rejects_links_and_oversized_files(tmp_path: Path) -> None:
    (tmp_path / "file").write_bytes(b"x")
    (tmp_path / "hard").hardlink_to(tmp_path / "file")
    (tmp_path / "soft").symlink_to(tmp_path / "file")
    (tmp_path / "big").write_bytes(b"x" * (deploy.MAX_FILE_BYTES + 1))
    assert deploy._read_regular(tmp_path / "absent") is None
    for name in ("hard", "soft", "big"):
        with pytest.raises(deploy.DeployError):
            deploy._read_regular(tmp_path / name)


def test_release_lock_path_rules(host: FakeHost) -> None:
    assert deploy._release_lock_path_safe()
    deploy.LOCK_PATH.write_text("")
    deploy.LOCK_PATH.chmod(0o666)
    assert not deploy._release_lock_path_safe()
    deploy.LOCK_PATH.chmod(0o600)
    assert deploy._release_lock_path_safe()


# ---- remote entry point and local half ----------------------------------------------------------


def _remote(capsys: pytest.CaptureFixture[str], *argv: str) -> tuple[int, dict]:
    code = deploy.main(["--remote", *argv])
    return code, json.loads(capsys.readouterr().out)


def _artifact_args() -> list[str]:
    return [f"{path}={sha}" for path, sha in HASHES.items()]


def test_remote_preflight_apply_verify_and_rollback_round_trip(host: FakeHost, capsys: pytest.CaptureFixture[str]) -> None:
    b64 = base64.b64encode(CONF).decode()
    code, payload = _remote(capsys, "--conf-b64", b64, "preflight", RID, COMMIT, *_artifact_args())
    assert code == 0 and payload["passed"] is True
    code, payload = _remote(capsys, "--conf-b64", b64, "apply", RID, COMMIT, *_artifact_args())
    assert code == 0 and payload["status"] == "success"
    code, verified = _remote(capsys, "verify", RID, COMMIT, *_artifact_args())
    assert code == 0 and verified["passed"] is True and verified["backup_directory"] == payload["backup_directory"]
    assert verified["rollback_supported"] is True
    code, rolled = _remote(capsys, "rollback", RID, "--backup", payload["backup_directory"])
    assert code == 0 and rolled["status"] == "rolled_back"
    code, verified = _remote(capsys, "verify", RID, COMMIT, *_artifact_args())
    assert code == 1 and verified["passed"] is False and verified["rollback_supported"] is True


@pytest.mark.parametrize(
    ("argv", "message"),
    [
        (["--conf-b64", base64.b64encode(CONF + b"#").decode(), "apply", RID, COMMIT], "differs from the sealed artifact"),
        (["--conf-b64", "!!!", "apply", RID, COMMIT], "not valid base64"),
        (["--conf-b64", base64.b64encode(CONF).decode(), "apply", "1" * 64, COMMIT], "identity mismatch"),
        (["--conf-b64", base64.b64encode(CONF).decode(), "apply", RID, "main"], "identity mismatch"),
        (["rollback", RID], "approved backup path"),
        (["verify", "short", COMMIT], "invalid remote"),
    ],
)
def test_remote_refuses_inconsistent_requests_without_touching_the_host(
    host: FakeHost, capsys: pytest.CaptureFixture[str], argv: list[str], message: str
) -> None:
    code, payload = _remote(capsys, *argv, *([] if "rollback" in argv or "short" in argv else _artifact_args()))
    assert code == 1 and payload["status"] == "error" and message in payload["error"]
    assert host.mutating() == [] and host.installed() is None


def test_local_ssh_command_pipes_the_engine_and_sends_the_sealed_conf(monkeypatch: pytest.MonkeyPatch) -> None:
    seen: dict = {}

    def fake_run(args, *, timeout=15.0, input_bytes=None):
        seen.update(args=args, input=input_bytes, timeout=timeout)
        return _completed(args, 0, json.dumps({"status": "success"}))

    monkeypatch.setattr(deploy, "_run", fake_run)
    assert deploy._ssh_remote("apply", RID, COMMIT, HASHES, CONF) == {"status": "success"}
    assert seen["args"][:5] == ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8"] and seen["args"][5] == deploy.TARGET
    remote = shlex.split(seen["args"][6])
    assert remote[:6] == ["sudo", "-n", "/usr/bin/python3", "-", "--remote", "--conf-b64"]
    assert base64.b64decode(remote[6]) == CONF and remote[7:] == ["apply", RID, COMMIT, *_artifact_args()]
    assert seen["input"] == Path(deploy.__file__).read_bytes()
    with pytest.raises(deploy.DeployError):
        deploy._ssh_remote("rollback", RID, COMMIT, HASHES, None)


def test_local_rollback_command_accepts_only_the_release_scoped_backup_path(monkeypatch: pytest.MonkeyPatch) -> None:
    calls: list[list[str]] = []
    monkeypatch.setattr(
        deploy, "_run", lambda args, **kwargs: calls.append(args) or _completed(args, 0, json.dumps({"status": "rolled_back"}))
    )
    good = f"{deploy.BACKUP_ROOT}/20260101T000000Z-{RID[:12]}"
    for bad in (
        good + "; rm -rf /",
        good + " --x",
        f"{deploy.BACKUP_ROOT}/20260101T000000Z-{'0' * 12}",
        "/var/backups/other/20260101T000000Z-" + RID[:12],
        "relative",
    ):
        with pytest.raises(deploy.DeployError, match="exact release-scoped"):
            deploy._ssh_rollback(RID, bad)
    assert calls == []
    assert deploy._ssh_rollback(RID, good) == {"status": "rolled_back"}
    assert shlex.split(calls[0][6]) == ["sudo", "-n", "/usr/bin/python3", "-", "--remote", "rollback", RID, "--backup", good]


def test_decode_result_exit_codes_and_malformed_output() -> None:
    args = ["ssh"]
    assert deploy._decode_result(_completed(args, 1, '{"passed": false}'), "preflight") == {"passed": False}
    assert deploy._decode_result(_completed(args, 1, '{"passed": false}'), "verify") == {"passed": False}
    with pytest.raises(deploy.DeployError, match="boom"):
        deploy._decode_result(_completed(args, 1, '{"error": "boom"}'), "apply")
    with pytest.raises(deploy.DeployError, match="malformed"):
        deploy._decode_result(_completed(args, 0, "not json"), "apply")
    with pytest.raises(deploy.DeployError, match="not an object"):
        deploy._decode_result(_completed(args, 0, "[]"), "apply")


def test_local_half_binds_the_apply_to_the_checked_out_sealed_commit(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    head = {"value": COMMIT}

    def fake_git(args, **kwargs):
        if args[:2] == ["git", "rev-parse"]:
            return _completed(args, 0, head["value"])
        if args[:2] == ["git", "show"]:
            assert args[2] == f"{COMMIT}:{deploy.CONF_ARTIFACT}"
            return subprocess.CompletedProcess(args, 0, CONF, b"")
        raise AssertionError(args)

    monkeypatch.setattr(deploy, "_run", fake_git)
    assert deploy._assert_candidate_source(COMMIT, HASHES) == CONF
    head["value"] = "b" * 40
    with pytest.raises(deploy.DeployError, match="not the checked-out commit"):
        deploy._assert_candidate_source(COMMIT, HASHES)
    assert deploy._assert_candidate_source(COMMIT, HASHES, require_head=False) == CONF
    with pytest.raises(deploy.DeployError, match="hash mismatch"):
        deploy._assert_candidate_source(COMMIT, {deploy.CONF_ARTIFACT: "0" * 64}, require_head=False)


def test_local_half_refuses_a_committed_conf_that_is_not_the_bounded_persistent_policy(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    weak = CONF.replace(b"persistent", b"volatile")
    monkeypatch.setattr(deploy, "_run", lambda args, **kwargs: subprocess.CompletedProcess(args, 0, weak, b""))
    with pytest.raises(deploy.DeployError, match="bounded persistent-storage policy"):
        deploy._assert_candidate_source(COMMIT, {deploy.CONF_ARTIFACT: hashlib.sha256(weak).hexdigest()}, require_head=False)


def test_the_engine_never_requests_any_service_action_other_than_a_journald_restart() -> None:
    source = Path(deploy.__file__).read_text()
    assert set(re.findall(r'SYSTEMCTL, "([a-z-]+)"', source)) == {"show", "restart"}
    assert source.count('[SYSTEMCTL, "restart", JOURNALD]') == 1
