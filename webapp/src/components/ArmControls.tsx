import { useEffect, useRef, useState } from "react";

import type { CommandResult, RobotClient } from "../lib/client";
import { startCountdown } from "../lib/countdown";

const COUNTDOWN_S = 3;

interface Props {
  client: RobotClient;
  connected: boolean;
}

export function ArmControls({ client, connected }: Props) {
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState("");
  const [countdown, setCountdown] = useState(0);
  const cancelCountdown = useRef(() => {});

  useEffect(() => () => cancelCountdown.current(), [connected]);

  const request = async (command: () => Promise<CommandResult>) => {
    setBusy(true);
    try {
      const result = await command();
      setMessage(result.success ? result.message : `Failed: ${result.message}`);
    } catch (error) {
      setMessage(`Failed: ${error instanceof Error ? error.message : String(error)}`);
    } finally {
      setBusy(false);
    }
  };

  const standUp = () => {
    setMessage("");
    cancelCountdown.current = startCountdown(COUNTDOWN_S, setCountdown, () => {
      void request(() => client.standUp(true));
    });
  };

  const disabled = !connected || busy;
  return (
    <section className="panel" aria-label="Arming">
      <h2>Arming</h2>
      <div className="buttons">
        <button type="button" disabled={disabled || countdown > 0} onClick={standUp}>
          Stand up
        </button>
        <button
          type="button"
          disabled={disabled || countdown > 0}
          onClick={() => void request(() => client.standUp(false))}
        >
          Lie down
        </button>
        <button
          type="button"
          disabled={disabled || countdown > 0}
          onClick={() => void request(() => client.arm(true))}
        >
          Arm
        </button>
        <button
          type="button"
          className="danger"
          disabled={disabled}
          onClick={() => {
            cancelCountdown.current();
            void request(() => client.arm(false));
          }}
        >
          Disarm
        </button>
      </div>
      <p className="hint">
        Stand up: lay the robot on its front edge and keep clear, it shoots forwards. Lie down: it
        first moves back a little. Arm: hold it upright until it starts balancing.
      </p>
      {countdown > 0 && <p role="timer">Standing up in {countdown} …</p>}
      {message && <p role="alert">{message}</p>}
    </section>
  );
}
