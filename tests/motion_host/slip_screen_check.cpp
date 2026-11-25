#include "slip_screen.h"
#include <cassert>
#include <cmath>

int main()
{
  floortrial::SlipScreen normal, spinning, asymmetric, steadySpin, interrupted;
  for (unsigned k = 0; k <= 1000; ++k)
  {
    float t = k*.001f;
    normal.sample(1000*k, .5f*t*t, -.4f*t, 1, -.4f, true);
    spinning.sample(1000*k, t*t, 0, 0, 0, true);
    asymmetric.sample(1000*k, .2f*t, t, 0, 0, true);
    // Equal wheel spin at a constant indicated speed is unobservable.
    steadySpin.sample(1000*k, .3f*t, 0, 0, 0, true);
    interrupted.sample(1000*k,.2f*t,t,0,0,k%150 < 140);
  }
  assert(normal.windows==10 && normal.covered>.89f && normal.gaps==0);
  assert(normal.peakAccel<.001f && normal.peakYaw<.001f);
  assert(spinning.firstAccel>.29f && spinning.firstAccel<.31f && spinning.firstYaw<0);
  assert(asymmetric.firstYaw>.19f && asymmetric.firstYaw<.21f && asymmetric.firstAccel<0);
  assert(steadySpin.firstAccel<0 && steadySpin.firstYaw<0);
  assert(interrupted.gaps>0 && interrupted.firstYaw<0 && interrupted.covered==0);
}
