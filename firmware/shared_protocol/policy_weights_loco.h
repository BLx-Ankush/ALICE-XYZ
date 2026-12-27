#pragma once
namespace alice {
// Inputs are SI units, with normalized ToF residuals. Values from virtual-plant PD tuning.
constexpr float w1[3][12]={
 {2.05f,0,.28f,0,.8f,-.34f},{0,2.7f,0,.2f},{0,0,0,0,0,0,-.14f,.14f}};
constexpr float w2[6][3]={
 {0,.833f,0},{0,-1.667f,0},{2,0,-1},
 {0,-.833f,0},{0,1.667f,0},{2,0,1}};
}
