// REQ-HUD-10 / AC3: the ONLY output of swarm_dashboard. Typed OperatorRequest to the swarm_operator
// gateway request topic. Live mode sends it through the guarded rosbridge transport (rosbridge.ts); mock mode only acks locally.
// No other publish path may exist (enforced by tests/lint_publish.mjs). Never a drone/PX4 topic.
import { OperatorAck, OperatorRequest } from "./types";

export const GATEWAY_REQUEST_TOPIC = "/operator/request";
export const GATEWAY_ACK_TOPIC = "/operator/ack"; // subscribe-only

const KEEP = 100; // [ENG] bounded history

export interface GatewayTransport { send(topic: string, req: OperatorRequest): void }

export class OperatorGateway {
  private seq: number;
  readonly sent: OperatorRequest[] = [];
  /** Answers to stream() requests of this session. */
  onStreamAck?: (a: OperatorAck) => void;
  private streamed = new Set<number>();
  private pending = new Map<number, (a: OperatorAck) => void>();
  /** `seqBase` keeps acks of different HUD sessions / senders apart (live mode). send() throws if the request cannot leave. */
  constructor(private transport: GatewayTransport, seqBase = 0) { this.seq = seqBase; }

  request(partial: Omit<OperatorRequest, "seq">): Promise<OperatorAck> {
    const req = this.emit_(partial);
    return new Promise((res) => this.pending.set(req.seq, res));
  }
  /** A repeated request (manual velocity): nothing waits for it, so nothing accumulates if answers never come. */
  stream(partial: Omit<OperatorRequest, "seq">): number {
    const req = this.emit_(partial);
    this.streamed.add(req.seq);
    if (this.streamed.size > KEEP) this.streamed.delete(this.streamed.values().next().value!);
    return req.seq;
  }
  onAck(a: OperatorAck): void {
    if (this.streamed.delete(a.seq)) { this.onStreamAck?.(a); return; }
    this.pending.get(a.seq)?.(a); this.pending.delete(a.seq);
  }
  private emit_(partial: Omit<OperatorRequest, "seq">): OperatorRequest {
    const req: OperatorRequest = { ...partial, seq: ++this.seq };
    this.transport.send(GATEWAY_REQUEST_TOPIC, req);
    this.sent.push(req);
    if (this.sent.length > KEEP) this.sent.shift();
    return req;
  }
}

/** Mock transport: records the request and acks it locally. Offline mode only. */
export class MockGatewayTransport implements GatewayTransport {
  gw?: OperatorGateway;
  send(topic: string, req: OperatorRequest): void {
    if (topic !== GATEWAY_REQUEST_TOPIC) throw new Error(`blocked publish to ${topic}: only ${GATEWAY_REQUEST_TOPIC} allowed`);
    setTimeout(() => this.gw?.onAck({ seq: req.seq, accepted: true, reason: "mock-ack" }), 50);
  }
}
