/** Keyboard contract & target policy summary helper rendered cleanly on demand. */
export function formatControlContractSummary(): string {
  return [
    "Controls: A/Left, D/Right, W/Space Jump, S Roll, P Pause, R Reset, G Toggle Agent, C Camera",
    "Focus Navigation: Tab / Shift+Tab navigate UI controls cleanly without toggling AI",
    "Target Policy: Kestrel-04 verified locally | Official Subway Surfers permission-blocked (SYBO ToS)",
  ].join("\n");
}
