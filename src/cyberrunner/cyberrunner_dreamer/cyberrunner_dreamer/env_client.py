import os
import sys

import rclpy

from dreamerv3 import agent as agt
from dreamerv3 import embodied
from dreamerv3.embodied.run.parallel import env as run_env
from dreamerv3.train import make_env


def _config(argv):
    parsed, other = embodied.Flags(configs=["cyberrunner", "small"]).parse_known(argv)
    config = embodied.Config(agt.Agent.configs["defaults"])
    for name in parsed.configs:
        config = config.update(agt.Agent.configs[name])
    config = embodied.Flags(config).parse(other)
    config = config.update(
        run=config.run.update(
            actor_addr=os.environ.get(
                "CYBERRUNNER_ACTOR_ADDR",
                config.run.actor_addr,
            ),
            actor_batch=int(os.environ.get("CYBERRUNNER_ACTOR_BATCH", 1)),
        ),
        envs=config.envs.update(amount=1, parallel="none"),
    )
    return config


def main(args=None):
    rclpy.init(args=args)
    config = _config(sys.argv[1:] if args is None else args)
    run_args = embodied.Config(
        **config.run,
        logdir=config.logdir,
        batch_steps=config.batch_size * config.batch_length,
    )
    run_env(lambda: make_env(config), config.run.actor_addr, 0, run_args)


if __name__ == "__main__":
    main()
