/*
 *
 * IIR (Infinite Impulse Response) First-Order Filter
 *
 * Implements a discrete-time first-order IIR filter.
 * Constant term alpha sets the amount of filtering. 0 = no filtering, 1 = max.
 * filtering
 *
 * Written by: Philip M. Salmony @ philsal.co.uk
 * Last changed: 01 Dec 2019
 *
 */

#ifndef IIR_FIRST_ORDER_H
#define IIR_FIRST_ORDER_H

#include <stdint.h>

/* The filter state keeps 16 fractional bits.  Storing it as a whole number
 * and truncating each update made a rising input settle up to
 * 1000 / (1000 - alpha) counts low (about 100 mm/s at alpha = 990). */
#define IIR_STATE_ONE 65536

typedef struct {
  int32_t alpha;
  int32_t out;
  int64_t state; /* output * IIR_STATE_ONE */
} IIRFirstOrder;

void IIRFirstOrder_Init(IIRFirstOrder *filt, int32_t alpha) {
  filt->alpha = alpha;
  filt->out = 0;
  filt->state = 0;
}

int32_t IIRFirstOrder_Update(IIRFirstOrder *filt, int32_t in) {
  int64_t error = (int64_t)in * IIR_STATE_ONE - filt->state;
  int64_t half = IIR_STATE_ONE / 2;

  filt->state += (1000 - filt->alpha) * error / 1000;
  /* Round to nearest, symmetrically about zero. */
  filt->out = (int32_t)((filt->state + (filt->state >= 0 ? half : -half)) /
                        IIR_STATE_ONE);
  return filt->out;
}

#endif
