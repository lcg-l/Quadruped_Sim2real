#include <gtest/gtest.h>
#include "quadruped_fsm/flip_trajectory.h"
#include <fstream>
#include <limits>
#include <cstdio>
#include <unistd.h>
namespace quadruped_fsm {
TEST(FlipTrajectoryTest, TorqueEnvelopeLimitsMotoringAndKeepsBraking) {
    EXPECT_DOUBLE_EQ(flipTorque(100,0,9),9);
    EXPECT_DOUBLE_EQ(flipTorque(-100,0,9.5),-9.5);
    EXPECT_DOUBLE_EQ(flipTorque(100,21,9),0);
    EXPECT_DOUBLE_EQ(flipTorque(-100,21,9),-9);
    EXPECT_LT(flipTorque(9,19,9),2);
    EXPECT_DOUBLE_EQ(flipTorque(std::numeric_limits<double>::quiet_NaN(),0,9),0);
    EXPECT_DOUBLE_EQ(flipTorque(100,0,10),0);
}
TEST(FlipTrajectoryTest, RejectsMissingCorruptAndPartialTrajectories) {
    FlipTrajectory t;JointArray lo,hi;lo.fill(-3);hi.fill(3);std::string error;
    EXPECT_FALSE(t.load("/nonexistent/flip.csv",lo,hi,9,&error));
    char name[]="/tmp/flip-trajectory-test-XXXXXX";
    int fd=mkstemp(name); ASSERT_GE(fd,0);close(fd);
    {std::ofstream f(name);f<<"0,3,60,0.3,9,0,0,0,0,0,0,0,0,0,0,0,0\n";}
    EXPECT_FALSE(t.load(name,lo,hi,9,&error));EXPECT_FALSE(t.ready());
    {std::ofstream f(name);for(int i=0;i<800;++i) {
        f<<i*0.0025<<","<<(i<200?1:i<400?3:4)<<",60,0.3,9";
        for(int j=0;j<12;++j) { f<<","<<i*0.001; }
        f<<"\n";
    }}
    ASSERT_TRUE(t.load(name,lo,hi,9,&error))<<error;
    EXPECT_NEAR(t.sample(.0024).target[0],0,1e-9);
    EXPECT_NEAR(t.sample(.0025).target[0],.001,1e-9);
    EXPECT_NEAR(t.sample(10).target[0],.799,1e-9);
    EXPECT_FALSE(t.load(name,lo,hi,8,&error));EXPECT_FALSE(t.ready());
    std::remove(name);
}
}
