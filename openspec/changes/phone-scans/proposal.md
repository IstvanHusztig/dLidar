# Proposal

## Why

The phone app gets a scan manager: the user sees the recordings on the scanner, gives them meaningful names and deletes those not needed, without a computer. Every recording has its own folder in `~/PointCloudDump/` since `scan-folders`, so a folder is the unit to manage.

## What Changes

- Three phone-protocol commands, protocol stays 1, each listed in `hello`, bond required:
  - `scans.list {before?, limit?}` → `{"scans":[{"name","modified","bytes","recording"}],"more"}`: every folder directly in the output directory, newest first, paged by an opaque cursor (`limit` 1–50, default 20), each answer at most 16 KiB.
  - `scans.rename {name, new_name}` → `{}`: the folder only, the files inside keep their names. A new name is 1 to 255 bytes of UTF-8 (the app sends NFC), without `/`, without control characters (U+0000–U+001F, U+007F–U+009F) and not starting with `.`; everything else is allowed, spaces, emoji and `: * ? " < > | \` included, and is used as it is (no trimming). Errors `not_found`, `exists`, `bad_request`, `busy`.
  - `scans.delete {name}` → `{}` once the folder and everything in it is gone. Errors `not_found`, `bad_request`, `busy`.
- `busy` only for the scan being recorded or saved (state `recording` or `finalizing`); the refusal is written to the log as a warning.
- A name that leaves the output directory (`/`, `.`, `..`, a leading `.`) is `bad_request`.
- Numbering (`NextScanNumber`) counts only folders named `<anything>-scan-<digits>`; a folder renamed to another name is ignored for numbering (as decided by the user), so its number may be used again by a later scan.
- New error codes `not_found` and `exists`.

## Capabilities

### New Capabilities
- `phone-scans`: listing, renaming and deleting recordings from a remote client.

### Modified Capabilities
None (the numbering rule of `recording-layout` already ignores other folders).

## Impact

- Code: port `src/application/ports/scan_store.h`; use case `src/application/remote/scans.h` (names, `busy`, the `recording` flag); `FileScanStore` in `src/adapters/storage/`; `PhoneServer` and `protocol_codec.cpp` (commands, arguments, page fitting, error codes); `PhoneLink::Start` and `main.cpp` pass it through.
- Phone protocol: three added commands and two error codes (`docs/phone-protocol.md`); older apps are unaffected.
- Recordings: their content is unchanged; golden replay stays byte-identical.
- Docs: `docs/phone-protocol.md`, `docs/manual.html`, `docs/architecture.md`, `CLAUDE.md`.
