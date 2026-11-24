// REQ-HUD-10 / AC3: the ONLY output of swarm_dashboard. Typed OperatorRequest to the swarm_operator
// gateway request topic. This is a stub: in this WP nothing leaves the browser except a mock ack.
// No other publish path may exist (enforced by tests/lint_publish.mjs). Never a drone/PX4 topic.
import { OperatorAck, OperatorRequest } from "./types";

export const GATEWAY_REQUEST_TOPIC = "/operator/request";
export const GATEWAY_ACK_TOPIC = "/operator/ack"; // subscribe-only

export interface GatewayTransport { send(topic: string, req: OperatorRequest): void }

export class OperatorGateway {
  private seq = 0;
  readonly sent: OperatorRequest[] = [];
  private pending = new Map<number, (a: OperatorAck) => void>();
  constructor(private transport: GatewayTransport) {}

  request(partial: Omit<OperatorRequest, "seq">): Promise<OperatorAck> {
    const req: OperatorRequest = { ...partial, seq: ++this.seq };
    this.sent.push(req);
    this.transport.send(GATEWAY_REQUEST_TOPIC, req);
    return new Promise((res) => this.pending.set(req.seq, res));
  }
  onAck(a: OperatorAck): void { this.pending.get(a.seq)?.(a); this.pending.delete(a.seq); }
}

/** Mock transport: records the request and acks it locally. Replaced by a rosbridge transport later (ADR-4). */
export class MockGatewayTransport implements GatewayTransport {
  gw?: OperatorGateway;
  send(topic: string, req: OperatorRequest): void {
    if (topic !== GATEWAY_REQUEST_TOPIC) throw new Error(`blocked publish to ${topic}: only ${GATEWAY_REQUEST_TOPIC} allowed`);
    setTimeout(() => this.gw?.onAck({ seq: req.seq, accepted: true, reason: "mock-ack" }), 50);
  }
}
