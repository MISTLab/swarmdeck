/** Keyboard shortcut for arming (or disarming) point-navigation goal mode. */
export function isGoalShortcut(event: {
  key: string;
  code?: string;
  ctrlKey?: boolean;
  metaKey?: boolean;
  altKey?: boolean;
  repeat?: boolean;
}): boolean {
  if (event.repeat || event.ctrlKey || event.metaKey || event.altKey) return false;
  return event.key.toLowerCase() === 'g' || event.code === 'KeyG';
}
