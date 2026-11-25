// Structured stubs for later WPs. Each panel has a stable id + owning requirement; they render a labelled placeholder.
export interface PanelStub { id: string; req: string; title: string }
export const PANEL_STUBS: PanelStub[] = [
  { id: "boundary", req: "REQ-HUD-2", title: "Mission boundary" },
  { id: "fog", req: "REQ-HUD-3", title: "Fog-of-war / coverage" },
  { id: "overlays", req: "REQ-HUD-4", title: "Overlays" },
  { id: "mode", req: "REQ-HUD-7", title: "Gamepad chord ring (mode indicator and keyboard deadman are live)" },
  { id: "observations", req: "REQ-HUD-8", title: "Observations (mark / dismiss / re-observation requested)" },
  { id: "intent", req: "REQ-HUD-9", title: "Intent / release / appoint leader" },
];
