import {
  BroadcastFrame,
  PixelPreviewResponse,
  ReviewFrame,
  RouteComparisonReport,
} from "../types.js";

/** WebSocket + REST API client managing real-time frame subscriptions and error reporting. */
export class TransitClient {
  private ws: WebSocket | null = null;
  private onFrame: (frame: BroadcastFrame) => void;
  private onError: (msg: string | null) => void;
  private reconnectTimer: number | null = null;

  constructor(
    onFrame: (frame: BroadcastFrame) => void,
    onError: (msg: string | null) => void,
  ) {
    this.onFrame = onFrame;
    this.onError = onError;
  }

  public connect(): void {
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    const url = `${proto}//${window.location.host}/ws`;
    this.ws = new WebSocket(url);

    this.ws.onopen = () => {
      this.onError(null);
    };

    this.ws.onmessage = (ev) => {
      try {
        const frame = JSON.parse(String(ev.data)) as BroadcastFrame;
        this.onFrame(frame);
      } catch (err) {
        this.onError(`Telemetry decode error: ${String(err)}`);
      }
    };

    this.ws.onerror = () => {
      this.onError("WebSocket connection error; attempting reconnect...");
    };

    this.ws.onclose = () => {
      this.onError("Live stream disconnected; reconnecting...");
      if (this.reconnectTimer !== null) {
        window.clearTimeout(this.reconnectTimer);
      }
      this.reconnectTimer = window.setTimeout(() => this.connect(), 1000);
    };
  }

  public async sendCommand(cmd: Record<string, unknown>): Promise<BroadcastFrame | null> {
    if (this.ws && this.ws.readyState === WebSocket.OPEN && cmd.type === "input") {
      this.ws.send(JSON.stringify(cmd));
      return null;
    }
    const resp = await fetch("/api/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(cmd),
    });
    const data = await resp.json();
    if (!resp.ok) {
      const msg = (data as { error?: string }).error || `HTTP ${resp.status}`;
      this.onError(msg);
      throw new Error(msg);
    }
    this.onError(null);
    return data as BroadcastFrame;
  }

  public async fetchReview(): Promise<{ crash: unknown; frames: ReviewFrame[] }> {
    const r = await fetch("/api/review");
    if (!r.ok) throw new Error(`Review fetch failed: HTTP ${r.status}`);
    return (await r.json()) as { crash: unknown; frames: ReviewFrame[] };
  }

  public async fetchCompare(
    seed: number,
    stratum: string,
    chunks: number,
  ): Promise<RouteComparisonReport> {
    const r = await fetch(
      `/api/compare?seed=${encodeURIComponent(seed)}&stratum=${encodeURIComponent(stratum)}&chunks=${chunks}`,
    );
    if (!r.ok) throw new Error(`Compare failed: HTTP ${r.status}`);
    return (await r.json()) as RouteComparisonReport;
  }

  public async fetchPixelPreview(): Promise<PixelPreviewResponse> {
    const r = await fetch("/api/pixel-frame");
    if (!r.ok) throw new Error(`Pixel frame failed: HTTP ${r.status}`);
    return (await r.json()) as PixelPreviewResponse;
  }

  public async restoreCheckpoint(jsonText: string): Promise<BroadcastFrame> {
    const r = await fetch("/api/checkpoint/restore", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: jsonText,
    });
    const data = await r.json();
    if (!r.ok) {
      const msg = (data as { error?: string }).error || `HTTP ${r.status}`;
      this.onError(msg);
      throw new Error(msg);
    }
    this.onError(null);
    return data as BroadcastFrame;
  }
}
