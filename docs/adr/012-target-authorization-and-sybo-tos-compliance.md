# ADR-012: Target Authorization Policy and Permission-Blocked Official Titles

- Status: Accepted
- Date: 2026-12-06

## Context

Autonomous agents targeting third-party commercial game clients or public web play portals risk Terms of Service violations and unauthorized automation. At the same time, clean target separation must demonstrate real architectural portability across an explicitly permitted local/private interface without bypassing publisher controls.

## Decision

`crates/tr-adapter` enforces `TargetAuthorization::validate` against every non-testbed endpoint. Public play portals, embedded promotional web pages, and livestreams are unconditionally rejected with `AdapterRejectionReason::PublicPlayAutomationForbidden`. Missing explicit publisher permission tokens reject with `MissingPermissionReference`. Official Subway Surfers live execution is explicitly documented and marked `permission-blocked` in `docs/TARGETS.md` citing `https://sybogames.com/terms-of-service/`.

## Consequences

1. Zero unauthorized automation code or circumvention logic exists anywhere in the repository.
2. Live adaptation runs only against the verified internal `Kestrel-04` testbed or explicitly authorized private development interfaces using `TADP` replay-protected wire packets.
