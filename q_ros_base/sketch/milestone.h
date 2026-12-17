// Which bring-up stage to build. `./run.sh --milestone N` rewrites this line.
//   1  data flow only: fake encoders, fake IMU, LED instead of motors
//   2  real encoders, motor outputs off (turn the wheels by hand)
//   3  + real ICM-20948
//   4  + real motors, closed-loop speed control
#define MILESTONE 1
