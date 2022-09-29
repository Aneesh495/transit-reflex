import { formatControlContractSummary } from "./controls_help.js";
import { ExperimentLabController } from "./experiment_lab.js";
import { HealthDiagnosticsView } from "./policy_matrix.js";

/** Inspector tab controller for Safety Invariant Audits, Target Coverage (SYBO ToS), and Ablations. */
export class DiagnosticsInspector {
  private outEl: HTMLElement | null;
  private experimentLab: ExperimentLabController;
  private healthView: HealthDiagnosticsView;

  constructor(outputElementId: string) {
    this.outEl = document.getElementById(outputElementId);
    this.experimentLab = new ExperimentLabController(outputElementId);
    this.healthView = new HealthDiagnosticsView(outputElementId);
    document.getElementById("btn-health-detail")?.addEventListener("click", () => {
      void this.healthView.loadDetailedHealth();
    });
    document.getElementById("btn-run-ablation")?.addEventListener("click", () => {
      void this.experimentLab.runAblationSuite();
    });
    document.getElementById("btn-export-ablation")?.addEventListener("click", () => {
      this.experimentLab.exportAblationCsv();
    });
  }

  public async runSafetyAudit(): Promise<void> {
    if (!this.outEl) return;
    this.outEl.textContent = "Running regulator edge audit & manifold fuzzer...";
    try {
      const r = await fetch("/api/safety-audit");
      const data = await r.json();
      const lines = [
        `Seed: ${data.seed}`,
        `Regulator Edge Samples: ${data.edge_audit.total_samples} | False-Safe: ${data.edge_audit.total_false_safe_violations} | Verified: ${data.edge_audit.closed_invariant_verified}`,
        `Manifold Fuzz Samples: ${data.boundary_fuzz.iterations} | False-Safe: ${data.boundary_fuzz.false_safe_violations}`,
        `Clearance Mean/Min: ${Number(data.boundary_fuzz.clearance_mean_m).toFixed(3)}m / ${Number(data.boundary_fuzz.clearance_min_m).toFixed(3)}m`,
      ];
      this.outEl.textContent = lines.join("\n");
    } catch (err) {
      this.outEl.textContent = `Safety audit error: ${String(err)}`;
    }
  }

  public async loadTargetAdapterStatus(): Promise<void> {
    if (!this.outEl) return;
    this.outEl.textContent = "Querying adapter protocol & SYBO ToS status...";
    try {
      const r = await fetch("/api/adapter-status");
      const data = await r.json();
      const lines = [
        `Protocol: ${data.protocol} (Source: ${data.source_sha})`,
        ...data.targets.map(
          (t: { id: string; status: string; terms_reference: string }) =>
            `- ${t.id}: [${t.status}] (${t.terms_reference})`,
        ),
        formatControlContractSummary(),
      ];
      this.outEl.textContent = lines.join("\n");
    } catch (err) {
      this.outEl.textContent = `Adapter status error: ${String(err)}`;
    }
  }

  public async runCompositeSuite(): Promise<void> {
    if (!this.outEl) return;
    this.outEl.textContent = "Auditing 8 composite adversarial scenarios...";
    try {
      const r = await fetch("/api/composite-suite");
      const data = await r.json();
      const lines = [
        `Composite Suite: ${data.certified_count}/${data.scenarios.length} survival certified | ${data.dual_feasible_count} dual-feasible`,
        ...data.scenarios.map(
          (s: { scenario: string; survival_certified: boolean; avoid_coins_feasible: boolean; min_survival_clearance_m: number }) =>
            `- ${s.scenario}: survive=${s.survival_certified}, avoid=${s.avoid_coins_feasible}, clr=${Number(s.min_survival_clearance_m).toFixed(3)}m`,
        ),
      ];
      this.outEl.textContent = lines.join("\n");
    } catch (err) {
      this.outEl.textContent = `Composite suite error: ${String(err)}`;
    }
  }
}
