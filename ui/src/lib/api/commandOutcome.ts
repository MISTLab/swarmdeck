import type { Alert, CommandResult } from '../types/protocol.ts';

/** Keep the latest outcome per control, so the drive stream cannot flood alerts. */
export function commandOutcomeAlert(result: CommandResult, now = Date.now() / 1000): Alert {
  return {
    id: `command_${result.robot_id}_${result.command}`,
    level: result.outcome === 'accepted' ? 'info' : 'warn', kind: 'fault',
    robot_id: result.robot_id || null,
    message: `${result.command}: ${result.outcome.replace('_', ' ')} — ${result.reason}`,
    detail: `Command ${result.command_id}`,
    t_wall: now, acknowledged: false
  };
}
