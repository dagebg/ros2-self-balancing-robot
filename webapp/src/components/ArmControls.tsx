import { useState } from "react";

import type { CommandResult, RobotClient } from "../lib/client";

interface Props {
  client: RobotClient;
  connected: boolean;
}

export function ArmControls({ client, connected }: Props) {
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState("");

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

  const disabled = !connected || busy;
  return (
    <section className="panel" aria-label="Arming">
      <h2>Arming</h2>
      <div className="buttons">
        <button
          type="button"
          disabled={disabled}
          onClick={() => void request(() => client.standUp(true))}
        >
          Stand up
        </button>
        <button
          type="button"
          disabled={disabled}
          onClick={() => void request(() => client.standUp(false))}
        >
          Lie down
        </button>
        <button
          type="button"
          disabled={disabled}
          onClick={() => void request(() => client.arm(true))}
        >
          Arm
        </button>
        <button
          type="button"
          className="danger"
          disabled={disabled}
          onClick={() => void request(() => client.arm(false))}
        >
          Disarm
        </button>
      </div>
      <p className="hint">
        Stand up: lay the robot on its front edge and keep clear, it shoots forwards at once. Lie
        down: it first moves back a little. Arm: hold it upright until it starts balancing.
      </p>
      {message && <p role="alert">{message}</p>}
    </section>
  );
}
