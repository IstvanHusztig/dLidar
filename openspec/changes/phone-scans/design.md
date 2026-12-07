# Design

## Context

Since `scan-folders` each recording is a folder `<station>-scan-<nr>` in the output directory; older recordings may also be in `recovered_<time>/` folders or flat files. `FileRecordingStorage::Location()` names the current or last folder; `ScannerController::Status()` gives the state and location from any thread. Phone requests are handled on the phone loop's thread, `log.get` already reads inline there and fits a page into 16 KiB (`EncodeLogPage`).

## Decisions

1. **Port `ScanStore`** (`List`, `Rename`, `Delete`, `FolderName(location)`), implemented by `FileScanStore` in the storage adapter (the only code that touches the folders). **Use case `Scans`** in `application/remote/` holds the rules: the name rules, `busy` for the active scan, the `recording` flag. The active scan is `FolderName(status.location)` while the state is `recording` or `finalizing` (in `preparing` the new folder does not exist yet and the location still names the last one).
2. **What is listed:** every directory directly in the output directory whose name does not start with `.` (scan folders, renamed ones, `recovered_<time>/`), never symlinks, never flat files. Order: `modified` (the folder's mtime) descending, then name. Cursor: `"<mtime>/<name>"` of the last entry, opaque to the client; a page continues strictly after it, so a deleted or renamed entry never breaks paging.
3. **bytes:** sum of the regular files in the folder (recursively, symlinks not followed); a scan folder has 5–6 files, so a page costs a few hundred `stat` calls.
4. **Rename** with `renameat2(RENAME_NOREPLACE)`: atomic, `exists` when the target is there. Files inside are not touched (their NNNN stays).
5. **Delete** with `std::filesystem::remove_all` on the folder, inline on the phone loop; the answer follows when it is gone. Unlinking a LAZ of a few hundred MB on ext4 takes well under a second; the loop is busy for that time (events wait, nothing is lost).
6. **Names:** an existing name must be non-empty, at most 255 bytes, contain no `/` and not start with `.` (otherwise `bad_request`); a new name follows the app's rule: 1 to 255 bytes of UTF-8 (the app sends NFC), without `/`, without control characters (U+0000–U+001F, U+007F–U+009F) and not starting with `.`; everything else is allowed, spaces, emoji and `: * ? " < > | \` included, and is used as it is (no trimming). Names reach the file system only through `renameat2`/`remove_all` (no shell, no globbing, no format strings); the rename log line escapes control characters.
7. **Logging:** `phone: rename A -> B`, `phone: delete A`; a refusal for the active scan is `WARNING: phone: delete of A refused, it is being recorded` (and the same for rename), so `log.get` shows it at level warning.

## Risks / Trade-offs

- [A renamed folder is ignored for numbering] → a later scan may get the same number (`lidar0007.laz` in two folders); folder names stay unique. User's decision.
- [Deleting the last recording's folder] → `location` still names it until the next recording; harmless.
- [Delete blocks the phone loop briefly] → accepted, like `log.get`.
