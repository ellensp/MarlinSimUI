#pragma once

//
// Does this machine draw with a pen? Marlin has no plotter option, so a pen is assumed on a machine with a sign of one:
// hanging-plotter kinematics, the Pen Up / Pen Down menu, or no extruder and no laser or spindle either.
// Any other machine gets one with '#define SIM_PLOTTER' in its configuration (such as a plotter using T0, T1... for its pens).
//

#include <src/inc/MarlinConfig.h>

#if ANY(POLARGRAPH, PEN_UP_DOWN_MENU, SIM_PLOTTER) || (EXTRUDERS == 0 && !HAS_CUTTER)
  #define SIM_PEN 1
#else
  #define SIM_PEN 0
#endif
