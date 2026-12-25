# Shipping a commit to Lyra

`deploy/deploy.py` is the only way to put this repository on the Raspberry Pi. A release is the tree of one commit in
`/opt/pan-tilt-gimbal/releases/<commit>`, every unit runs from the symlink `/opt/pan-tilt-gimbal/current`, and every
service switches together. Run it with `uv run`, from a checkout of `main` on a machine that reaches Lyra over ssh:

```sh
uv run deploy/deploy.py push       # ship HEAD
uv run deploy/deploy.py status     # the commit each service runs, and its health, against HEAD
uv run deploy/deploy.py rollback   # back to the release before this one
```

The last line says how it ended, and the exit code is 0 only when every service runs the commit and is healthy.

## What a push does

1. It refuses uncommitted changes in `src`, `tools`, `web` or `deploy`, and a commit that is not on `origin/main` (fetch first).
2. It sends those four directories, without the benchmark and the diagnostics.
3. It refuses, with nothing changed, unless the control API reports motor power off, no speed lease and no motion. When the
   API is not running at all there is nothing to protect and the push goes on. When it runs but does not answer, look why
   and stop it by hand.
4. It saves the files it is about to replace and stops every service, so the CAN device is free before the new owner starts.
   Then it installs the units and host files that differ, moves `current` and starts the services.
5. It gives the services 60 seconds to report the new commit and be healthy. If one does not, it prints what is wrong with
   that service and its last log lines, puts the files and the old release back, starts those again and exits with 1.

A missing IMU or display therefore also fails a push. Pushing the commit that already runs changes nothing, or repairs what
was edited by hand on the Pi. The settings and histories in `/var/lib` belong to no release and are never touched.

The last three releases are kept. `rollback` takes the same way back as a failed push, one release at a time, and asks for
motor power off in the same way. The files a switch replaced are in `/opt/pan-tilt-gimbal/backups/` for as long as that
switch can be undone.

`REBOOT NEEDED` names files the Pi reads only when it boots: the journal limits, the display and fan overlays, and the fan
block in `config.txt`. The tool never reboots. After the reboot, `status` tells whether everything came up.

## The first push

It takes over the installation of the earlier release tools. The unit names stay. The `p900-*` units,
`pan-tilt-gimbal-control.service` and the drop-ins that override `ExecStart` (the lists `RETIRED_UNITS` and `RETIRED` in
the tool) move into the backup, and `rollback` puts them back. The old release directories and the copies in `/usr/local`
stay where they are, unused, until someone deletes them.

## Once per SD card

These are not part of a release. On a new card, do them by hand:

- `include gimbal-st7789.txt` in `/boot/firmware/config.txt`, and `fbcon=map:1` in `/boot/firmware/cmdline.txt`;
- `/lib/firmware/gimbal-st7789.bin`, written by `tools/gimbal_tft_display.py build-init <file>`;
- `/usr/local/bin/mediamtx` v1.21.0, and the user `mediamtx` in the group `video`;
- `tailscale serve --bg 8787` for the operator page.

The page on Oscar is a preview from the checkout, kept running by `deploy/config/com.chenliangyu.pan-tilt-gimbal-panel.plist`
as a LaunchAgent. It is not part of a push.
