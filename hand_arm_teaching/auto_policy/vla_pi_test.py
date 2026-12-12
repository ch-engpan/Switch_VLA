import dataclasses
import enum
import logging
import socket

import tyro

import sys
import os

# Add openpi/src to sys.path dynamically
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
OPENPI_SRC = os.path.join(BASE_DIR, "pi_src", "src")
if OPENPI_SRC not in sys.path:
    sys.path.insert(0, OPENPI_SRC)

# Add openpi-client/src to sys.path
OPENPI_CLIENT_SRC = os.path.join(BASE_DIR, "pi_src", "packages", "openpi-client", "src")
if OPENPI_CLIENT_SRC not in sys.path:
    sys.path.insert(0, OPENPI_CLIENT_SRC)

from openpi.policies import policy as _policy
from openpi.policies import policy_config as _policy_config
from openpi.serving import websocket_policy_server
from openpi.training import config as _config
import numpy as np
import time

# uv run scripts/serve_policy.py policy:checkpoint --policy.config=pi0_fast_libero --policy.dir=checkpoints/pi0_fast_libero/my_experiment/20000 

class EnvMode(enum.Enum):
    """Supported environments."""

    ALOHA = "aloha"
    ALOHA_SIM = "aloha_sim"
    DROID = "droid"
    LIBERO = "libero"


@dataclasses.dataclass
class Checkpoint:
    """Load a policy from a trained checkpoint."""

    # Training config name (e.g., "pi0_aloha_sim").
    config: str
    # Checkpoint directory (e.g., "checkpoints/pi0_aloha_sim/exp/10000").
    dir: str


@dataclasses.dataclass
class Default:
    """Use the default policy for the given environment."""


@dataclasses.dataclass
class Args:
    """Arguments for the serve_policy script."""

    # Environment to serve the policy for. This is only used when serving default policies.
    env: EnvMode = EnvMode.ALOHA_SIM

    # If provided, will be used in case the "prompt" key is not present in the data, or if the model doesn't have a default
    # prompt.
    # default_prompt: str | None = None
    default_prompt: str = "xxx"

    # Port to serve the policy on.
    port: int = 8000
    # Record the policy's behavior for debugging.
    record: bool = False

    # Specifies how to load the policy. If not provided, the default policy for the environment will be used.
    policy: Checkpoint | Default = dataclasses.field(default_factory=Default)


# Default checkpoints that should be used for each environment.
DEFAULT_CHECKPOINT: dict[EnvMode, Checkpoint] = {
    EnvMode.ALOHA: Checkpoint(
        config="pi0_aloha",
        dir="s3://openpi-assets/checkpoints/pi0_base",
    ),
    EnvMode.ALOHA_SIM: Checkpoint(
        config="pi0_aloha_sim",
        dir="s3://openpi-assets/checkpoints/pi0_aloha_sim",
    ),
    EnvMode.DROID: Checkpoint(
        config="pi0_fast_droid",
        dir="s3://openpi-assets/checkpoints/pi0_fast_droid",
    ),
    EnvMode.LIBERO: Checkpoint(
        config="pi0_fast_libero",
        dir="s3://openpi-assets/checkpoints/pi0_fast_libero",
    ),
}


def create_default_policy(env: EnvMode, *, default_prompt: str | None = None) -> _policy.Policy:
    """Create a default policy for the given environment."""
    if checkpoint := DEFAULT_CHECKPOINT.get(env):
        return _policy_config.create_trained_policy(
            _config.get_config(checkpoint.config), checkpoint.dir, default_prompt=default_prompt
        )
    raise ValueError(f"Unsupported environment mode: {env}")


def create_policy(args: Args) -> _policy.Policy:
    """Create a policy from the given arguments."""
    match args.policy:
        case Checkpoint():
            return _policy_config.create_trained_policy(
                _config.get_config(args.policy.config), args.policy.dir, default_prompt=args.default_prompt
            )
        case Default():
            return create_default_policy(args.env, default_prompt=args.default_prompt)

# uv run scripts/serve_policy.py policy:checkpoint --default-prompt="xxxx" --policy.config=pi0_myDataset --policy.dir=checkpoints/pi0_myDataset/my_experiment_postit_bottle2/20000  

def main(args: Args) -> None:
    # policy = create_policy(args)
    config = _config.get_config("pi0_myDataset")
    checkpoint_dir = "/home/robo/Projects/p7_vla/pi_0/pi_0_code/openpi/checkpoints/pi0_myDataset/my_experiment_postit_bottle2/20000"

    # Create a trained policy.
    policy = _policy_config.create_trained_policy(config, checkpoint_dir)


    for step in range(100):
    # Inside the episode loop, construct the observation.
    # Resize images on the client side to minimize bandwidth / latency. Always return images in uint8 format.
    # We provide utilities for resizing images + uint8 conversion so you match the training routines.
    # The typical resize_size for pre-trained pi0 models is 224.
    # Note that the proprioceptive `state` can be passed unnormalized, normalization will be handled on the server side.
    # Generate random dummy images (shape: 224x224x3, uint8)
        dummy_image = np.random.randint(0, 256, (224, 224, 3), dtype=np.uint8)
        dummy_wrist_image = np.random.randint(0, 256, (224, 224, 3), dtype=np.uint8)

        # Generate dummy state (e.g., vector of 10 random floats)
        dummy_state = np.random.randn(7)

        # Dummy prompt
        dummy_prompt = "Pick up the red block and place it on the blue area."

        # Observation dictionary with dummy data
        observation = {
            "observation/image": dummy_image,
            "observation/wrist_image": dummy_wrist_image,
            "observation/state": dummy_state,
            "prompt": dummy_prompt,
        }
        t1 = time.time()
        action_chunk = policy.infer(observation)["actions"]
        print("Inference time:", time.time() - t1)
        print("Action chunk shape:", action_chunk.shape)





        # observation = {
        #     "observation/image": image_tools.convert_to_uint8(
        #         image_tools.resize_with_pad(img, 224, 224)
        #     ),
        #     "observation/wrist_image": image_tools.convert_to_uint8(
        #         image_tools.resize_with_pad(wrist_img, 224, 224)
        #     ),
        #     "observation/state": state,
        #     "prompt": task_instruction,
        # }

        # Call the policy server with the current observation.
        # This returns an action chunk of shape (action_horizon, action_dim).
        # Note that you typically only need to call the policy every N steps and execute steps
        # from the predicted action chunk open-loop in the remaining steps.
        
        


    # policy_metadata = policy.metadata

    # # Record the policy's behavior.
    # if args.record:
    #     policy = _policy.PolicyRecorder(policy, "policy_records")

    # hostname = socket.gethostname()
    # local_ip = socket.gethostbyname(hostname)
    # logging.info("Creating server (host: %s, ip: %s)", hostname, local_ip)

    # server = websocket_policy_server.WebsocketPolicyServer(
    #     policy=policy,
    #     host="0.0.0.0",
    #     port=args.port,
    #     metadata=policy_metadata,
    # )
    # server.serve_forever()


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, force=True)
    main(tyro.cli(Args))
