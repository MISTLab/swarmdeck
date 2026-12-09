import type { Alert, CommandResult } from '../types/protocol.ts';

/** Keep the latest outcome per control, so the drive stream cannot flood alerts. */
export function commandOutcomeAlert(result: CommandResult, now = Date.now() / 1000): Alert {
  const command = result.command === 'start_explore' ? 'explore' : result.command;
  return {
    id: `command_${result.robot_id}_${command}`,
    level: ['accepted', 'sent'].includes(result.outcome) ? 'info' : 'warn', kind: 'fault',
    robot_id: result.robot_id || null,
    message: `${result.command}: ${result.outcome.replace('_', ' ')} — ${result.reason}`,
    detail: `Command ${result.command_id}`,
    t_wall: now, acknowledged: false
  };
}

/** Successful commands are silent: the robot's motion and state show them.
 * Only refusals and undelivered commands raise a toast, and a later success
 * on the same control clears that toast. */
export function applyCommandOutcome(
  sink: { addAlert(a: Alert): void; clearAlert(id: string): void },
  result: CommandResult
): void {
  const alert = commandOutcomeAlert(result);
  if (['accepted', 'sent'].includes(result.outcome)) sink.clearAlert(alert.id);
  else sink.addAlert(alert);
}

/** Safety alerts always take the limited toast slots before command receipts. */
export function prioritizeAlerts(alerts: Alert[]): Alert[] {
  const rank = (a: Alert) => ({ critical: 3, warn: 2, info: 1 }[a.level]) * 2
    - Number(a.id.startsWith('command_'));
  return [...alerts].sort((a, b) => rank(b) - rank(a));
}
