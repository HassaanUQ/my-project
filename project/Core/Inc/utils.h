/**
  ******************************************************************************
  * @file    utils.h
  * @brief   Small helpers shared by several modules.
  ******************************************************************************
  */
#ifndef UTILS_H
#define UTILS_H

/* Limit v to the range [lo, hi] */
static inline float clampf(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

#endif /* UTILS_H */
