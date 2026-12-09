export function navigationFailureTooltip(
  navStatus: string,
  reason: string | null | undefined
): string | null {
  if (navStatus !== 'failed') return null;
  const value = typeof reason === 'string' ? reason.trim() : '';
  return value ? `Navigation failed: ${value}` : null;
}

export function explorationLabel(status: string | undefined): string {
  if (status === 'paused_teleop') return 'EXPLORATION PAUSED (TELEOP)';
  if (status === 'starting') return 'EXPLORE STARTING';
  if (status === 'waiting') return 'EXPLORE WAITING';
  return 'EXPLORING';
}

export interface RobotExplorationControl {
  label: 'Explore' | 'Resume exploring' | 'Stop exploring';
  start: boolean;
  disabled: boolean;
  title: string;
}

/**
 * The robot card's own exploration button, so one stuck robot can be
 * restarted (or stopped) without stopping the whole fleet.
 */
export function robotExplorationControl(robot: {
  online: boolean;
  mode: string;
  exploration_status?: string | null;
}): RobotExplorationControl {
  if (robot.mode === 'explore' || robot.exploration_status === 'paused_teleop') {
    return {
      label: 'Stop exploring',
      start: false,
      disabled: false,
      title: 'Stop exploration on this robot only'
    };
  }
  const interrupted = ['blocked', 'locally_exhausted', 'waiting'].includes(
    robot.exploration_status ?? ''
  );
  return {
    label: interrupted ? 'Resume exploring' : 'Explore',
    start: true,
    disabled: !robot.online || robot.mode === 'estop',
    title: !robot.online
      ? 'Robot offline'
      : robot.mode === 'estop'
        ? 'Release the e-stop first'
        : 'Start exploration on this robot only; the rest of the fleet keeps going'
  };
}
