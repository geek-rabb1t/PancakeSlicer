export interface PreflightFinding {
  severity: 'error' | 'warning';
  code: string;
  message: string;
  layer: number;
  x: number;
  y: number;
  z: number;
  line: number;
  count: number;
}

export interface PreflightReport {
  clean: boolean;
  errors: number;
  warnings: number;
  findings: PreflightFinding[];
}

export interface PreflightGroup { code: string; title: string; error: boolean; findings: PreflightFinding[] }

const TITLES: Record<string, string> = {
  malformed_move: 'Broken G-code line',
  bad_speed: 'Impossible speed',
  bad_arc: 'Broken arc',
  off_bed: 'Prints off the bed',
  travel_off_bed: 'Moves off the bed',
  too_tall: 'Too tall for the printer',
  below_bed: 'Goes below the bed',
  wrong_height: 'Wrong height',
  nozzle_hits_print: 'Nozzle hits the print',
  extruder_runaway: 'Extruder runaway',
  extruder_backward: 'Extruder runs backward',
  flow_spike: 'Flow spike',
  blob: 'Blob',
  starts_retracted: 'Starts without filament',
  missing_retract: 'Missing retraction',
  cold_nozzle: 'Cold nozzle',
  wrong_temperature: 'Wrong temperature',
  wrong_mode: 'Wrong printer mode',
  lost_position: 'Lost position',
  floating: 'Prints in mid-air',
  printed_twice: 'Printed twice',
  may_tip_over: 'May tip over',
};

export function readPreflight(record: Record<string, unknown> | undefined): PreflightReport | null {
  const report = record?.preflight as PreflightReport | undefined;
  return report && Array.isArray(report.findings) ? report : null;
}

export function preflightFault(record: Record<string, unknown> | undefined): { text: string; block: boolean } | undefined {
  const findings = readPreflight(record)?.findings, broken = findings?.find((f) => f.code === 'malformed_move'), error = broken ?? findings?.find((f) => f.severity === 'error');
  if (!error) return undefined;
  const layer = Math.max(1, error.layer);
  return { text: broken ? `Broken G-code line on layer ${layer}: ${error.message}` : `Pre-flight error on layer ${layer}: ${error.code.replaceAll('_', ' ')} (${error.message})`, block: !!broken };
}

export function groupFindings(report: PreflightReport): PreflightGroup[] {
  const groups = new Map<string, PreflightGroup>();
  for (const f of report.findings) {
    const group = groups.get(f.code) ?? { code: f.code, title: TITLES[f.code] ?? 'Print problem', error: false, findings: [] };
    group.error ||= f.severity === 'error';
    group.findings.push(f);
    groups.set(f.code, group);
  }
  return [...groups.values()].sort((a, b) => Number(b.error) - Number(a.error));
}
