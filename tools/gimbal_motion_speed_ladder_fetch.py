"""Download and verify one remote motion speed-ladder research archive."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import sys
import tempfile
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit, urlunsplit
from urllib.request import Request, urlopen
import uuid


PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_API_BASE_URL = "http://100.99.30.38:8765"
MANIFEST_SCHEMA = "pan-tilt-gimbal.motion-speed-ladder.archive.v1"
ARCHIVE_SIDECARS = ("manifest.json", "manifest.sha256", "SHA256SUMS")
RESERVED_ARTIFACTS = (
    *ARCHIVE_SIDECARS,
    "fetch-receipt.json",
)
RESERVED_ARTIFACT_ROOTS = frozenset(name.casefold() for name in RESERVED_ARTIFACTS)
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
CHUNK_BYTES = 1024 * 1024


class ArchiveFetchError(RuntimeError):
    """Raised when a research archive is incomplete or fails verification."""


def _canonical_session_id(value: str) -> str:
    try:
        canonical = str(uuid.UUID(value))
    except (ValueError, TypeError, AttributeError) as exc:
        raise ValueError("session_id must be a canonical UUID") from exc
    if canonical != value:
        raise ValueError("session_id must be a canonical UUID")
    return canonical


def _safe_relative_path(value: Any) -> tuple[str, ...]:
    if not isinstance(value, str) or not value or "\\" in value:
        raise ArchiveFetchError("manifest contains an invalid artifact path")
    path = PurePosixPath(value)
    if (
        path.is_absolute()
        or not path.parts
        or path.as_posix() != value
        or any(part in {"", ".", ".."} for part in path.parts)
    ):
        raise ArchiveFetchError(f"artifact path escapes the archive: {value!r}")
    return path.parts


def _build_url(base_url: str, path: str, query: dict[str, str] | None = None) -> str:
    parsed = urlsplit(base_url)
    if parsed.scheme not in {"http", "https"} or not parsed.netloc or parsed.username or parsed.password:
        raise ValueError("base_url must be an HTTP(S) URL without embedded credentials")
    base_path = parsed.path.rstrip("/")
    return urlunsplit((parsed.scheme, parsed.netloc, f"{base_path}{path}", urlencode(query or {}), ""))


def _read_json_url(url: str, timeout: float) -> dict[str, Any]:
    request = Request(url, headers={"Accept": "application/json", "Cache-Control": "no-cache"})
    try:
        with urlopen(request, timeout=timeout) as response:
            payload = json.loads(response.read().decode("utf-8"))
    except (HTTPError, URLError, TimeoutError, OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ArchiveFetchError(f"could not read archive manifest: {exc}") from exc
    if not isinstance(payload, dict) or payload.get("status") != "ok":
        raise ArchiveFetchError(f"manifest endpoint returned an error: {payload}")
    manifest = payload.get("manifest")
    if not isinstance(manifest, dict):
        raise ArchiveFetchError("manifest endpoint did not return a manifest object")
    return manifest


def _download_file(url: str, destination: Path, timeout: float) -> tuple[int, str]:
    request = Request(url, headers={"Accept": "application/octet-stream", "Cache-Control": "no-cache"})
    digest = hashlib.sha256()
    size = 0
    try:
        with urlopen(request, timeout=timeout) as response, destination.open("xb") as output:
            while chunk := response.read(CHUNK_BYTES):
                output.write(chunk)
                digest.update(chunk)
                size += len(chunk)
            output.flush()
            os.fsync(output.fileno())
    except (HTTPError, URLError, TimeoutError, OSError) as exc:
        raise ArchiveFetchError(f"could not download {destination.name}: {exc}") from exc
    return size, digest.hexdigest()


def _validate_manifest(manifest: dict[str, Any], session_id: str) -> list[dict[str, Any]]:
    if manifest.get("schema") != MANIFEST_SCHEMA or manifest.get("session_id") != session_id:
        raise ArchiveFetchError("manifest schema or session ID does not match the requested archive")
    files = manifest.get("files")
    if not isinstance(files, list) or not files:
        raise ArchiveFetchError("manifest does not contain any archived files")
    seen: set[str] = set()
    seen_normalized_paths: set[tuple[str, ...]] = set()
    seen_directory_prefixes: set[tuple[str, ...]] = set()
    validated = []
    for item in files:
        if not isinstance(item, dict):
            raise ArchiveFetchError("manifest contains a malformed file entry")
        relative_path = item.get("path")
        path_parts = _safe_relative_path(relative_path)
        if path_parts[0].casefold() in RESERVED_ARTIFACT_ROOTS or relative_path in seen:
            raise ArchiveFetchError(f"manifest contains a duplicate or reserved path: {relative_path}")
        normalized_parts = tuple(part.casefold() for part in path_parts)
        if normalized_parts in seen_normalized_paths:
            raise ArchiveFetchError(f"manifest contains a duplicate path for this filesystem: {relative_path}")
        if normalized_parts in seen_directory_prefixes or any(
            normalized_parts[:length] in seen_normalized_paths
            for length in range(1, len(normalized_parts))
        ):
            raise ArchiveFetchError(f"manifest artifact file paths overlap: {relative_path}")
        size = item.get("bytes")
        digest = item.get("sha256")
        if isinstance(size, bool) or not isinstance(size, int) or size < 0:
            raise ArchiveFetchError(f"manifest contains an invalid file size for {relative_path}")
        if not isinstance(digest, str) or not SHA256_RE.fullmatch(digest):
            raise ArchiveFetchError(f"manifest contains an invalid SHA-256 digest for {relative_path}")
        seen.add(relative_path)
        seen_normalized_paths.add(normalized_parts)
        seen_directory_prefixes.update(
            normalized_parts[:length] for length in range(1, len(normalized_parts))
        )
        validated.append({"path": relative_path, "bytes": size, "sha256": digest})
    checksum = manifest.get("sha256sums_sha256")
    if not isinstance(checksum, str) or not SHA256_RE.fullmatch(checksum):
        raise ArchiveFetchError("manifest contains an invalid SHA256SUMS digest")
    return validated


def _verify_archive(destination: Path, manifest: dict[str, Any], files: list[dict[str, Any]]) -> None:
    raw_manifest = (destination / "manifest.json").read_bytes()
    parsed_manifest = json.loads(raw_manifest.decode("utf-8"))
    if parsed_manifest != manifest:
        raise ArchiveFetchError("downloaded manifest.json differs from the API manifest response")

    manifest_digest = hashlib.sha256(raw_manifest).hexdigest()
    expected_manifest_sidecar = f"{manifest_digest}  manifest.json\n"
    if (destination / "manifest.sha256").read_text(encoding="ascii") != expected_manifest_sidecar:
        raise ArchiveFetchError("manifest.sha256 does not match manifest.json")

    expected_sums = "".join(
        f"{item['sha256']}  {item['path']}  {item['bytes']} bytes\n"
        for item in files
    )
    sums_path = destination / "SHA256SUMS"
    sums_bytes = sums_path.read_bytes()
    if hashlib.sha256(sums_bytes).hexdigest() != manifest["sha256sums_sha256"]:
        raise ArchiveFetchError("SHA256SUMS does not match the manifest digest")
    if sums_bytes.decode("utf-8") != expected_sums:
        raise ArchiveFetchError("SHA256SUMS entries differ from the manifest file list")

    for item in files:
        path = destination.joinpath(*_safe_relative_path(item["path"]))
        info = path.lstat()
        if path.is_symlink() or not path.is_file() or info.st_nlink != 1:
            raise ArchiveFetchError(f"downloaded artifact is not a regular file: {item['path']}")
        if info.st_size != item["bytes"]:
            raise ArchiveFetchError(f"downloaded artifact size mismatch: {item['path']}")
        digest_state = hashlib.sha256()
        with path.open("rb") as source:
            for chunk in iter(lambda: source.read(CHUNK_BYTES), b""):
                digest_state.update(chunk)
        digest = digest_state.hexdigest()
        if digest != item["sha256"]:
            raise ArchiveFetchError(f"downloaded artifact SHA-256 mismatch: {item['path']}")


def fetch_session(
    base_url: str,
    session_id: str,
    output_root: Path,
    *,
    timeout: float = 30.0,
) -> Path:
    session_id = _canonical_session_id(session_id)
    if not (0.1 <= timeout <= 600.0):
        raise ValueError("timeout must be between 0.1 and 600 seconds")
    manifest_url = _build_url(
        base_url,
        "/api/experiment/motion-speed-ladder/manifest",
        {"session_id": session_id},
    )
    manifest = _read_json_url(manifest_url, timeout)
    files = _validate_manifest(manifest, session_id)

    output_root = Path(output_root)
    output_root.mkdir(parents=True, exist_ok=True)
    if output_root.is_symlink() or not output_root.is_dir():
        raise ArchiveFetchError("output root must be a real directory, not a symlink")
    output_root = output_root.resolve(strict=True)
    target = output_root / session_id
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"refusing to overwrite an existing research archive: {target}")
    staging = Path(tempfile.mkdtemp(prefix=f".{session_id}.partial-", dir=output_root))

    try:
        artifact_items = [*files, *({"path": name} for name in ARCHIVE_SIDECARS)]
        for item in artifact_items:
            relative_path = item["path"]
            destination = staging.joinpath(*_safe_relative_path(relative_path))
            destination.parent.mkdir(parents=True, exist_ok=True)
            artifact_url = _build_url(
                base_url,
                "/api/experiment/motion-speed-ladder/artifact",
                {"session_id": session_id, "path": relative_path},
            )
            size, digest = _download_file(artifact_url, destination, timeout)
            if "bytes" in item and size != item["bytes"]:
                raise ArchiveFetchError(f"downloaded artifact size mismatch: {relative_path}")
            if "sha256" in item and digest != item["sha256"]:
                raise ArchiveFetchError(f"downloaded artifact SHA-256 mismatch: {relative_path}")

        _verify_archive(staging, manifest, files)
        receipt = {
            "schema": "pan-tilt-gimbal.motion-speed-ladder.fetch-receipt.v1",
            "session_id": session_id,
            "source_api": urlsplit(base_url)._replace(path="", query="", fragment="").geturl().rstrip("/"),
            "fetched_at_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "verified_file_count": len(files),
            "manifest_sha256": hashlib.sha256((staging / "manifest.json").read_bytes()).hexdigest(),
        }
        with (staging / "fetch-receipt.json").open("x", encoding="utf-8") as output:
            output.write(json.dumps(receipt, ensure_ascii=False, sort_keys=True, indent=2) + "\n")
            output.flush()
            os.fsync(output.fileno())
        if target.exists() or target.is_symlink():
            raise FileExistsError(f"refusing to overwrite an existing research archive: {target}")
        staging.rename(target)
        return target
    except BaseException:
        # Completed downloads stay available for inspection; the next attempt
        # receives a different staging directory instead of overwriting them.
        raise


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session_id", help="canonical session UUID from the panel or status endpoint")
    parser.add_argument("--base-url", default=os.environ.get("GIMBAL_API_BASE_URL", DEFAULT_API_BASE_URL))
    parser.add_argument(
        "--output-root",
        type=Path,
        default=PROJECT_ROOT / "experiments" / "research",
        help="local ignored research folder (default: experiments/research)",
    )
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args(argv)
    try:
        path = fetch_session(args.base_url, args.session_id, args.output_root, timeout=args.timeout)
    except (ArchiveFetchError, FileExistsError, OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
