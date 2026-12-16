// Copyright 2026, Open Source Robotics Foundation, Inc.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <cmath>

#include "tf2/impl/utils.hpp"

namespace tf2
{
namespace impl
{

// cos(pitch) below which yaw is reported as 0; the same as in
// tf2::Matrix3x3::getEulerYPR(), which explains the choice.
static constexpr double kGimbalLockTolerance = 1e-9;

double yawAndCosPitch(const tf2::Quaternion & q, double & cos_pitch)
{
  const double x = q.x(), y = q.y(), z = q.z(), w = q.w();
  // First column (m00, m10) of the rotation matrix of q, scaled by |q|^2.
  const double m00 = w * w + x * x - y * y - z * z;
  const double m10 = 2 * (x * y + w * z);
  cos_pitch = std::sqrt(m00 * m00 + m10 * m10);
  const double norm = x * x + y * y + z * z + w * w;
  return cos_pitch < kGimbalLockTolerance * norm ? 0.0 : std::atan2(m10, m00);
}

}  // namespace impl
}  // namespace tf2
