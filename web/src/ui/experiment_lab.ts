/** Interactive ablation and experiment matrix helper exporting live API tables to text & CSV. */
export interface AblationRow {
  variant: string;
  train_loss: number;
  val_loss: number;
  val_accuracy: number;
}

export class ExperimentLabController {
  private outputEl: HTMLElement | null;
  private lastAblation: AblationRow[] = [];

  constructor(outputId: string) {
    this.outputEl = document.getElementById(outputId);
  }

  public async runAblationSuite(): Promise<void> {
    if (!this.outputEl) return;
    this.outputEl.textContent = "Training 4-way feature ablation (36D vs masked channels)...";
    try {
      const resp = await fetch("/api/ablation");
      const rows = (await resp.json()) as AblationRow[];
      this.lastAblation = rows;
      const lines = [
        "Feature Ablation (AdamW 5 epochs):",
        "variant                 | train_loss | val_loss | val_acc",
        "------------------------+------------+----------+--------",
        ...rows.map(
          (r) =>
            `${r.variant.padEnd(23)} | ${r.train_loss.toFixed(4).padStart(10)} | ${r.val_loss.toFixed(4).padStart(8)} | ${(r.val_accuracy * 100).toFixed(1)}%`,
        ),
      ];
      this.outputEl.textContent = lines.join("\n");
    } catch (err) {
      this.outputEl.textContent = `Ablation error: ${String(err)}`;
    }
  }

  public exportAblationCsv(): void {
    if (this.lastAblation.length === 0) return;
    const header = "variant,train_loss,val_loss,val_accuracy\n";
    const body = this.lastAblation
      .map((r) => `${r.variant},${r.train_loss.toFixed(6)},${r.val_loss.toFixed(6)},${r.val_accuracy.toFixed(6)}`)
      .join("\n");
    const blob = new Blob([header + body], { type: "text/csv;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = "transit_reflex_ablation.csv";
    a.click();
    URL.revokeObjectURL(url);
  }
}
