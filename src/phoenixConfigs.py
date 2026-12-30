"""Workaround for a bug in Phoenix 6 27.0.0b1. Use freshConfig() for device configs.

In 27.0.0b1, every configs.TalonFXConfiguration() shares the SAME inner objects
(feedback, current_limits, ...), because they are mutable default arguments. So
changing one motor's config silently changes every other config object. With the
swerve, setting up module 0's steer motor to use its CANcoder made the other
modules' DRIVE motors read a CANcoder too: they saw ~0 speed and ran at full
output. CANcoderConfiguration, Pigeon2Configuration, etc. have the same problem.

TODO: once CTRE fixes this, freshConfig(X) can go back to plain X().
"""


def freshConfig[T](configType: type[T]) -> T:
    """A factory-default config that shares nothing with any other config.

    Use it anywhere you would write configs.SomethingConfiguration():

        config = freshConfig(configs.TalonFXConfiguration).with_current_limits(...)
    """
    config = configType()
    for name, value in vars(config).items():
        if hasattr(value, "serialize"):  # an inner config group, not a number
            setattr(config, name, type(value)())
    return config
