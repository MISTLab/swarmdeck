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

/** A key typed into a form field is text, not a shortcut. */
export function isTypingTarget(target: EventTarget | null): boolean {
  if (!target || !(target instanceof HTMLElement)) return false;
  return (
    target instanceof HTMLInputElement ||
    target instanceof HTMLTextAreaElement ||
    target instanceof HTMLSelectElement ||
    target.isContentEditable
  );
}

/**
 * What Esc does in the expanded video view: end goal mode first, and only a
 * second Esc collapses the view.
 */
export function expandedVideoEscape(goalMode: boolean): 'cancel_goal' | 'collapse_video' {
  return goalMode ? 'cancel_goal' : 'collapse_video';
}

/**
 * Whether G toggles goal mode in the expanded video view, where the drive
 * panel and its shortcut are hidden: it can always turn goal mode off, and
 * turns it on only for a camera robot that takes camera goals.
 */
export function expandedVideoTogglesGoal(goalMode: boolean, canCameraGoal: boolean): boolean {
  return goalMode || canCameraGoal;
}

/**
 * Move up / Move down for a drone: R and F beside WASD, Page Up and Page Down
 * beside the arrows. Browser and OS combinations (Ctrl+R) are left alone.
 */
export function verticalKey(event: {
  key: string;
  code?: string;
  ctrlKey?: boolean;
  metaKey?: boolean;
  altKey?: boolean;
}): 'rise' | 'descend' | null {
  if (event.ctrlKey || event.metaKey || event.altKey) return null;
  const key = event.key.toLowerCase();
  if (key === 'r' || event.code === 'KeyR' || event.key === 'PageUp') return 'rise';
  if (key === 'f' || event.code === 'KeyF' || event.key === 'PageDown') return 'descend';
  return null;
}
