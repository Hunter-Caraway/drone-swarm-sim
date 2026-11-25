// REQ-HUD-10 / AC3: the ONLY output of swarm_dashboard. Typed OperatorRequest to the swarm_operator
// gateway request topic. Live mode sends it through the guarded rosbridge transport (rosbridge.ts); mock mode only acks locally.
// No other publish path may exist (enforced by tests/lint_publish.mjs). Never a drone/PX4 topic.
import { OperatorAck, OperatorRequest } from "./types";

export const GATEWAY_REQUEST_TOPIC = "/operator/request";
export const GATEWAY_ACK_TOPIC = "/operator/ack"; // subscribe-only

export interface GatewayTransport { send(topic: string, req: OperatorRequest): void }

export class OperatorGateway {
  private seq: number;
  readonly sent: OperatorRequest[] = [];
  private pending = new Map<number, (a: OperatorAck) => void>();
  /** `seqBase` keeps acks of different HUD sessions / senders apart (live mode). send() throws if the request cannot leave. */
  constructor(private transport: GatewayTransport, seqBase = 0) { this.seq = seqBase; }

  request(partial: Omit<OperatorRequest, "seq">): Promise<OperatorAck> {
    const req: OperatorRequest = { ...partial, seq: ++this.seq };
    this.sent.push(req);
    this.transport.send(GATEWAY_REQUEST_TOPIC, req);
    return new Promise((res) => this.pending.set(req.seq, res));
  }
  onAck(a: OperatorAck): void { this.pending.get(a.seq)?.(a); this.pending.delete(a.seq); }
}

/** Mock transport: records the request and acks it locally. Offline mode only. */
export class MockGatewayTransport implements GatewayTransport {
  gw?: OperatorGateway;
  send(topic: string, req: OperatorRequest): void {
    if (topic !== GATEWAY_REQUEST_TOPIC) throw new Error(`blocked publish to ${topic}: only ${GATEWAY_REQUEST_TOPIC} allowed`);
    setTimeout(() => this.gw?.onAck({ seq: req.seq, accepted: true, reason: "mock-ack" }), 50);
  }
}
