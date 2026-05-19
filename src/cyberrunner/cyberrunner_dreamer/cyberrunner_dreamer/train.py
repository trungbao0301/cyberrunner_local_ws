import sys
import os
from datetime import datetime
import rclpy
from dreamerv3.train import main as train
from datetime import datetime


def main(args=None):
    rclpy.init(args=args)
    now = datetime.now()
    date_str = now.strftime("%m/%d/%Y, %H:%M:%S")
    date_str = now.strftime("%Y%m%d-%H%M%S")
    # Use a fresh run directory so incompatible old checkpoints are not loaded.
    argv = [
        "--configs",
        "cyberrunner",
        os.environ.get("CYBERRUNNER_MODEL_SIZE", "small"),
        "--task",
        "gym_cyberrunner_dreamer:cyberrunner-ros-v0",
        "--logdir",
        "~/cyberrunner_logs/" + date_str,
        "--replay_size",
        "1e6",
        "--run.script",
        os.environ.get("CYBERRUNNER_RUN_SCRIPT", "train"),
        "--run.train_ratio",
        os.environ.get("CYBERRUNNER_TRAIN_RATIO", "128"),
        "--run.save_every",
        "20",
        "--run.log_every",
        "10",
        "--jax.policy_devices",
        "0",
        "--jax.train_devices",
        "0",
        "--jax.platform",
        os.environ.get("CYBERRUNNER_JAX_PLATFORM", "cpu"),
        "--jax.precision",
        os.environ.get("CYBERRUNNER_JAX_PRECISION", "float32"),
        "--jax.prealloc",
        "False",
        "--run.actor_addr",
        os.environ.get("CYBERRUNNER_ACTOR_ADDR", "ipc:///tmp/5552"),
        "--run.actor_batch",
        os.environ.get("CYBERRUNNER_ACTOR_BATCH", "1"),
        "--envs.amount",
        os.environ.get("CYBERRUNNER_ENVS_AMOUNT", "1"),
        "--envs.parallel",
        os.environ.get("CYBERRUNNER_ENVS_PARALLEL", "none"),
    ]

    # import os
    # os.environ["CUDA_VISIBLE_DEVICES"] = "0"
    train(argv)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
