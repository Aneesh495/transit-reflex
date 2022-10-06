# Target Platforms and Compliance Status Matrix

Transit Reflex separates its domain physics/autonomy stack from external target runtimes through `crates/tr-adapter`. No code in this repository automates public browser play pages, embedded promotional pages, livestreams, or unauthorized third-party binaries.

## Supported and Blocked Targets

| Target ID | Display Name | Coverage Status | Version / Commit Anchor | Terms / Interface Reference |
| --- | --- | --- | --- | --- |
| `kestrel-04-local` | Transit Reflex Testbed (`Kestrel-04`) | `verified` | Workspace `HEAD` | Native fixed-step 60 Hz corridor & HTTP/WS server |
| `subway-surfers-official` | Subway Surfers (Official Live Releases) | `permission-blocked` | `N/A` (not executed) | [SYBO Games Terms of Service](https://sybogames.com/terms-of-service/) |
| `authorized-private-dev` | Publisher-Authorized Local Dev Interface | `unavailable` (requires explicit token & local IPC) | `TransitReflexAdapter/1.0` | Explicit `TargetAuthorization` + `TADP` wire protocol |

## Policy Enforcement in `tr-adapter`

`TargetAuthorization::validate` (`crates/tr-adapter/src/lib.rs`) rejects any target request matching:

- **Public Play / Livestreams (`PublicPlayAutomationForbidden`)**: HTTP/HTTPS URLs or public gameplay endpoints (`subwaysurfers`, `poki`, `crazygames`, `twitch`, `youtube`, `tiktok`, or non-local hosts when `local_private_interface == false`).
- **Missing Permission Token (`MissingPermissionReference`)**: Empty or whitespace-only `publisher_permission_ref` when attempting connection outside the self-contained testbed.

External target runs are enabled **only** if a publisher supplies an explicit development permission reference paired with a pinned private local IPC interface (`ws://127.0.0.1` or `unix://...`). Until such authorization exists, official live Subway Surfers execution remains explicitly reported as `permission-blocked` across CLI `doctor`, server `/api/adapter-status`, and release gate summaries.
