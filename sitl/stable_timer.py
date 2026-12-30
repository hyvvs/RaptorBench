"""Keep a periodic calibration timer stable in the disposable PX4 SITL tree.

On this PX4 revision a POSIX HRT callback can enqueue work outside the
timer lock. An arm transition changes the period from that work item while
the dispatcher may still be reinserting the same timer. The SIH exercise
keeps the original 20 ms period. The armed branch still resets the sampler
and returns immediately, so no calibration is performed while armed.
"""

_SWITCH = """\t\t\t\tif (!_armed && armed) {
\t\t\t\t\t// disarmed -> armed: run at minimal rate until disarmed
\t\t\t\t\tScheduleOnInterval(10_s);

\t\t\t\t} else if (_armed && !armed) {
\t\t\t\t\t// armed -> disarmed: start running again
\t\t\t\t\tScheduleOnInterval(INTERVAL_US);
\t\t\t\t}"""
_GUARDED = """#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX)
""" + _SWITCH + """
#endif // Raptor Bench POSIX SITL retains the original interval"""


def install(root):
    source=root/'src/modules/gyro_calibration/GyroCalibration.cpp'
    original=source.read_text()
    before='if (armed != _armed) {\n'
    after='\n\n\t\t\t\t_armed = armed;\n\t\t\t\tReset();\n\t\t\t\treturn;'
    if (original.count(_SWITCH)!=1 or
            'if (_armed) {\n\t\t// do nothing if armed\n\t\treturn;' not in original):
        raise ValueError('Unexpected gyro calibration implementation. Use PX4 v1.17.0.')
    if before+_GUARDED+after in original:
        return
    if before+_SWITCH+after not in original:
        raise ValueError('Unexpected gyro calibration transition. Use PX4 v1.17.0.')
    source.write_text(original.replace(_SWITCH,_GUARDED))
