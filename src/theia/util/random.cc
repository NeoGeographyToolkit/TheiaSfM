// Copyright (C) 2013 The Regents of the University of California (Regents).
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
//
//     * Neither the name of The Regents or University of California nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/util/random.h"

#include <glog/logging.h>
#include <random>

#include "theia/util/util.h"

namespace theia {

// Use a fixed seed, so that runs are reproducible.
RandomNumberGenerator::RandomNumberGenerator() {
  Seed(std::mt19937::default_seed);
}

RandomNumberGenerator::RandomNumberGenerator(const unsigned seed) {
  Seed(seed);
}

RandomNumberGenerator::RandomNumberGenerator(const unsigned seed,
                                             const uint64_t task_id) {
  seed_ = seed;
  std::seed_seq seq{seed,
                    static_cast<unsigned>(task_id & 0xffffffffu),
                    static_cast<unsigned>(task_id >> 32)};
  generator_.seed(seq);
}

void RandomNumberGenerator::Seed(const unsigned seed) {
  seed_ = seed;
  generator_.seed(seed);
}

unsigned RandomNumberGenerator::GetSeed() const {
  return seed_;
}

// Get a random double between lower and upper (inclusive).
double RandomNumberGenerator::RandDouble(const double lower,
                                         const double upper) {
  std::uniform_real_distribution<double> distribution(lower, upper);
  return distribution(generator_);
}

float RandomNumberGenerator::RandFloat(const float lower, const float upper) {
  std::uniform_real_distribution<float> distribution(lower, upper);
  return distribution(generator_);
}

// Get a random int between lower and upper (inclusive).
int RandomNumberGenerator::RandInt(const int lower, const int upper) {
  std::uniform_int_distribution<int> distribution(lower, upper);
  return distribution(generator_);
}

// Gaussian Distribution with the corresponding mean and std dev.
double RandomNumberGenerator::RandGaussian(const double mean,
                                           const double std_dev) {
  std::normal_distribution<double> distribution(mean, std_dev);
  return distribution(generator_);
}

Eigen::Vector2d RandomNumberGenerator::RandVector2d(const double min,
                                                    const double max) {
  return Eigen::Vector2d(RandDouble(min, max), RandDouble(min, max));
}

Eigen::Vector2d RandomNumberGenerator::RandVector2d() {
  return RandVector2d(-1.0, 1.0);
}

Eigen::Vector3d RandomNumberGenerator::RandVector3d(const double min,
                                                    const double max) {
  return Eigen::Vector3d(RandDouble(min, max),
                         RandDouble(min, max),
                         RandDouble(min, max));
}

Eigen::Vector3d RandomNumberGenerator::RandVector3d() {
  return RandVector3d(-1.0, 1.0);
}

Eigen::Vector4d RandomNumberGenerator::RandVector4d(const double min,
                                                    const double max) {
  return Eigen::Vector4d(RandDouble(min, max),
                         RandDouble(min, max),
                         RandDouble(min, max),
                         RandDouble(min, max));
}

Eigen::Vector4d RandomNumberGenerator::RandVector4d() {
  return RandVector4d(-1.0, 1.0);
}

// Make a number from the two names, the same on every platform and in every
// run, which std::hash does not guarantee. This is the standard FNV-1a hash,
// with a zero byte between the names, so ("ab", "c") and ("a", "bc") differ.
uint64_t TaskIdFromNames(const std::string& name1, const std::string& name2) {
  // The FNV-1a 64-bit offset basis and prime.
  const uint64_t kOffsetBasis = 14695981039346656037ull;
  const uint64_t kPrime = 1099511628211ull;
  uint64_t hash = kOffsetBasis;
  const std::string key = name1 + std::string(1, '\0') + name2;
  for (const unsigned char c : key) {
    hash ^= c;
    hash *= kPrime;
  }
  return hash;
}

}  // namespace theia
