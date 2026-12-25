/**
 * Calls `onTick` with the seconds left (0 at the end) and then `onDone`. Returns a function that
 * cancels it. It also cancels itself if the timer was suspended, for example because the phone was
 * locked: nobody expects the robot to move then.
 */
export function startCountdown(
  seconds: number,
  onTick: (left: number) => void,
  onDone: () => void,
): () => void {
  const end = Date.now() + seconds * 1000;
  let left = seconds;
  onTick(left);
  const timer = setInterval(() => {
    left -= 1;
    const late = Date.now() - (end - left * 1000);
    if (late > 1000) {
      left = 0;
    }
    onTick(left);
    if (left === 0) {
      clearInterval(timer);
      if (late <= 1000) {
        onDone();
      }
    }
  }, 1000);
  return () => {
    clearInterval(timer);
    onTick(0);
  };
}
