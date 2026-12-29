#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "pid.h"
int main(void) {
  pid_t p; pid_init(&p, 1.0f, 0.5f, 0.0f, 0.1f, -10.0f, 10.0f, 0.0f);
  float out = pid_step(&p, 10.0f, 0.0f, 0.0f);
  assert(out == 10.0f); /* output clamped */
  assert(p.integral == 0.0f); /* anti-windup froze integral */
  pid_init(&p, 1.0f, 0.0f, 0.0f, 0.1f, -10.0f, 10.0f, 0.0f);
  assert(fabsf(pid_step(&p, 5.0f, 3.0f, 0.0f) - 2.0f) < 1e-6f);
  printf("PID tests passed\n");
  return 0;
}
