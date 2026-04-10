#include <transforms.h>

using ur5::rcg2::scalar_t;




ur5::rcg2::shoulder_X_base::shoulder_X_base()
{
    this->ct.a_R_b(0,2) = 0;
    this->ct.r_ab_a(0) = 0;
    this->ct.a_R_b(1,2) = 0;
    this->ct.r_ab_a(1) = 0;
    this->ct.a_R_b(2,0) = 0;
    this->ct.a_R_b(2,1) = 0;
    this->ct.a_R_b(2,2) = 1;
    this->ct.r_ab_a(2) = -ModelConstants::shoulder_pan_tz;
    
    
    
    
}


const typename ur5::rcg2::shoulder_X_base& ur5::rcg2::shoulder_X_base::update(const state_t& q)
{
    scalar_t s__q0 = ScalarTraits::sin( q(0) );
    scalar_t c__q0 = ScalarTraits::cos( q(0) );

    this->ct.a_R_b(0,0) = c__q0;
    this->ct.a_R_b(0,1) = s__q0;
    this->ct.a_R_b(1,0) = -s__q0;
    this->ct.a_R_b(1,1) = c__q0;
    return *this;
}



ur5::rcg2::upper_arm_X_shoulder::upper_arm_X_shoulder()
{
    this->ct.a_R_b(0,0) = 0;
    this->ct.r_ab_a(0) = 0;
    this->ct.a_R_b(1,0) = 0;
    this->ct.r_ab_a(1) = 0;
    this->ct.a_R_b(2,0) = 1;
    this->ct.a_R_b(2,1) = 0;
    this->ct.a_R_b(2,2) = 0;
    this->ct.r_ab_a(2) = -ModelConstants::shoulder_lift_tx;
    
    
    
    
}


const typename ur5::rcg2::upper_arm_X_shoulder& ur5::rcg2::upper_arm_X_shoulder::update(const state_t& q)
{
    scalar_t s__q1 = ScalarTraits::sin( q(1) );
    scalar_t c__q1 = ScalarTraits::cos( q(1) );

    this->ct.a_R_b(0,1) = -s__q1;
    this->ct.a_R_b(0,2) = c__q1;
    this->ct.a_R_b(1,1) = -c__q1;
    this->ct.a_R_b(1,2) = -s__q1;
    return *this;
}



ur5::rcg2::forearm_X_upper_arm::forearm_X_upper_arm()
{
    this->ct.a_R_b(0,2) = 0;
    this->ct.a_R_b(1,2) = 0;
    this->ct.a_R_b(2,0) = 0;
    this->ct.a_R_b(2,1) = 0;
    this->ct.a_R_b(2,2) = 1;
    this->ct.r_ab_a(2) = -ModelConstants::elbow_tz;
    
    
    
    
}


const typename ur5::rcg2::forearm_X_upper_arm& ur5::rcg2::forearm_X_upper_arm::update(const state_t& q)
{
    scalar_t s__q2 = ScalarTraits::sin( q(2) );
    scalar_t c__q2 = ScalarTraits::cos( q(2) );

    this->ct.a_R_b(0,0) = c__q2;
    this->ct.a_R_b(0,1) = s__q2;
    this->ct.r_ab_a(0) = -ModelConstants::elbow_tx*c__q2;
    this->ct.a_R_b(1,0) = -s__q2;
    this->ct.a_R_b(1,1) = c__q2;
    this->ct.r_ab_a(1) = ModelConstants::elbow_tx*s__q2;
    return *this;
}



ur5::rcg2::wrist_1_X_forearm::wrist_1_X_forearm()
{
    this->ct.a_R_b(0,2) = 0;
    this->ct.a_R_b(1,2) = 0;
    this->ct.a_R_b(2,0) = 0;
    this->ct.a_R_b(2,1) = 0;
    this->ct.a_R_b(2,2) = 1;
    this->ct.r_ab_a(2) = -ModelConstants::wr1_tz;
    
    
    
    
}


const typename ur5::rcg2::wrist_1_X_forearm& ur5::rcg2::wrist_1_X_forearm::update(const state_t& q)
{
    scalar_t s__q3 = ScalarTraits::sin( q(3) );
    scalar_t c__q3 = ScalarTraits::cos( q(3) );

    this->ct.a_R_b(0,0) = c__q3;
    this->ct.a_R_b(0,1) = s__q3;
    this->ct.r_ab_a(0) = -ModelConstants::wr1_tx*c__q3;
    this->ct.a_R_b(1,0) = -s__q3;
    this->ct.a_R_b(1,1) = c__q3;
    this->ct.r_ab_a(1) = ModelConstants::wr1_tx*s__q3;
    return *this;
}



ur5::rcg2::wrist_2_X_wrist_1::wrist_2_X_wrist_1()
{
    this->ct.a_R_b(0,0) = 0;
    this->ct.r_ab_a(0) = 0;
    this->ct.a_R_b(1,0) = 0;
    this->ct.r_ab_a(1) = 0;
    this->ct.a_R_b(2,0) = 1;
    this->ct.a_R_b(2,1) = 0;
    this->ct.a_R_b(2,2) = 0;
    this->ct.r_ab_a(2) = -ModelConstants::wr2_tx;
    
    
    
    
}


const typename ur5::rcg2::wrist_2_X_wrist_1& ur5::rcg2::wrist_2_X_wrist_1::update(const state_t& q)
{
    scalar_t s__q4 = ScalarTraits::sin( q(4) );
    scalar_t c__q4 = ScalarTraits::cos( q(4) );

    this->ct.a_R_b(0,1) = -s__q4;
    this->ct.a_R_b(0,2) = c__q4;
    this->ct.a_R_b(1,1) = -c__q4;
    this->ct.a_R_b(1,2) = -s__q4;
    return *this;
}



ur5::rcg2::wrist_3_X_wrist_2::wrist_3_X_wrist_2()
{
    this->ct.a_R_b(0,0) = 0;
    this->ct.r_ab_a(0) = 0;
    this->ct.a_R_b(1,0) = 0;
    this->ct.r_ab_a(1) = 0;
    this->ct.a_R_b(2,0) = 1;
    this->ct.a_R_b(2,1) = 0;
    this->ct.a_R_b(2,2) = 0;
    this->ct.r_ab_a(2) = -ModelConstants::wr3_tx;
    
    
    
    
}


const typename ur5::rcg2::wrist_3_X_wrist_2& ur5::rcg2::wrist_3_X_wrist_2::update(const state_t& q)
{
    scalar_t s__q5 = ScalarTraits::sin( q(5) );
    scalar_t c__q5 = ScalarTraits::cos( q(5) );

    this->ct.a_R_b(0,1) = s__q5;
    this->ct.a_R_b(0,2) = -c__q5;
    this->ct.a_R_b(1,1) = c__q5;
    this->ct.a_R_b(1,2) = s__q5;
    return *this;
}





ur5::rcg2::Transforms::Transforms() :
m_shoulder_X_base(),m_upper_arm_X_shoulder(),m_forearm_X_upper_arm(),m_wrist_1_X_forearm(),m_wrist_2_X_wrist_1(),m_wrist_3_X_wrist_2()
{}



void ur5::rcg2::Transforms::update(const state_t& q)
{
    m_shoulder_X_base.update(q);
    m_upper_arm_X_shoulder.update(q);
    m_forearm_X_upper_arm.update(q);
    m_wrist_1_X_forearm.update(q);
    m_wrist_2_X_wrist_1.update(q);
    m_wrist_3_X_wrist_2.update(q);
}



