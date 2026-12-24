# PlatformIO pre-script for the motion builds: the Cortex-M4F's floating point unit.
# PlatformIO's stm32cube builder sets no -mfpu/-mfloat-abi; compiling and linking both need them.
Import("env")  # noqa: F821
fp = ["-mfloat-abi=hard", "-mfpu=fpv4-sp-d16"]
env.Append(CCFLAGS=fp, ASFLAGS=fp, LINKFLAGS=fp)  # noqa: F821
