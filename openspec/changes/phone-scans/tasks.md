# Tasks

## 1. Core and storage

- [x] 1.1 Port `src/application/ports/scan_store.h` and use case `src/application/remote/scans.h` (name rules, `busy` for the active scan, `recording` flag); verify in `tests/application/test_scans.cpp` with a fake store and a fake control
- [x] 1.2 `FileScanStore` (`src/adapters/storage/file_scan_store.{h,cpp}`): list (order, cursor, bytes, no dot folders, no symlinks, no files), rename (`RENAME_NOREPLACE`), delete, `FolderName`; verify in `tests/adapters/storage/test_file_scan_store.cpp` in a temp directory, including numbering after renaming the highest scan

## 2. Phone protocol

- [x] 2.1 Codec: `not_found`, `exists`, argument decoding, `EncodeScanPage` (fits 16 KiB, `more` from the last entry kept), empty result; `PhoneServer` registers the three commands with a `Scans`, logs them; `PhoneLink::Start` passes it; verify in the codec and server tests (hello, answers, errors, warning line, paging, size)
- [x] 2.2 `main.cpp`: `FileScanStore` on the output directory, `Scans` over the controller; verify with `tools/phone_client.py` on the dev board: list, rename, delete of a test folder

## 3. Docs and checks

- [x] 3.1 `docs/phone-protocol.md`, `docs/manual.html`, `docs/architecture.md`, `CLAUDE.md`; `ctest` passes including `architecture`
- [x] 3.2 `tools/golden_replay.sh HEAD <packets>`: recordings unchanged
