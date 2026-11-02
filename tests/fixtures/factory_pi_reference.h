#ifndef FACTORY_PI_REFERENCE_H
#define FACTORY_PI_REFERENCE_H
extern float factory_observed_output[4];
/* Original Ki is a per-cycle value. Run one comparison trace per process:
   the original reference has internal static states with no reset API. */
int FactoryPI_Update(unsigned channel, float encoder, float target, float kp, float ki_discrete);
#endif
