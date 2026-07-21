#pragma once

// RNG: small, fast, seedable pseudo-random number generator for general
// module usage (ported from NMPlatform/NMRNG.h). Multiply-with-carry (MWCG)
// approach by George Marsaglia (~1994).

#include <cfloat>
#include <climits>
#include <cstdint>

#include "epinephrine/core/Defines.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
class RNG
{
public:
  EPH_INLINE RNG() { setSeed(6291469); }
  EPH_INLINE explicit RNG(uint32_t seed) { setSeed(seed); }

  EPH_INLINE void setSeed(uint32_t seed)
  {
    // avoid seed == 0
    m_seed = seed + !seed;

    // scatter bits into the carry
    m_carry = (m_seed ^ 0xe995) ^ (m_seed >> 16);
    m_carry += (m_carry << 3);
    m_carry ^= (m_carry >> 4);
    m_carry *= 0x27d4eb2d;
    m_carry ^= (m_carry >> 15);
  }

  EPH_INLINE uint32_t genUInt32()
  {
    // see http://cliodhna.cop.uop.edu/~hetrick/na_faq.html for possible values of a
    const uint64_t a = 2051013963;

    // a * x + c
    const uint64_t temp = a * (uint64_t)m_seed + (uint64_t)m_carry;

    // the new x is the bottom 32 bits, the new carry is the top 32 bits
    m_seed = (uint32_t)(temp & UINT_MAX);
    m_carry = (uint32_t)((temp >> 32) & UINT_MAX);

    return m_seed;
  }

  EPH_INLINE uint32_t genUInt32(uint32_t vmin, uint32_t vmax)
  {
    return (uint32_t)(genFloat() * (float)(vmax - vmin) + (float)vmin);
  }

  /// float in range [0..1]
  EPH_INLINE float genFloat() { return (genUInt32() & 0x007fffff) * FLT_EPSILON; }

  /// float in range [minfv..maxfv]
  EPH_INLINE float genFloat(float minfv, float maxfv) { return genFloat() * (maxfv - minfv) + minfv; }

  EPH_INLINE bool genBool() { return (genUInt32() & 1) != 0; }

private:
  uint32_t m_seed;
  uint32_t m_carry;
};

//----------------------------------------------------------------------------------------------------------------------
// Wraps 9 independent RNG streams so different call sites within a module (e.g. one per child
// limb index) can draw decorrelated sequences from a single seeded module RNG.
class ModuleRNG
{
public:
  enum Constants
  {
    eMaxRNGs = 9
  };

  EPH_INLINE ModuleRNG() { setSeed(0x5bd1e995); }

  EPH_INLINE void setSeed(uint32_t seed)
  {
    static const uint32_t kStreamSeeds[eMaxRNGs] =
    {
      1893513180u, 1517746329u, 1447497129u, 1781943330u, 1655692410u,
      1967773755u, 1606218150u, 1075433238u, 1557985959u
    };
    for (int i = 0; i < eMaxRNGs; ++i)
    {
      m_rng[i].setSeed(kStreamSeeds[i] ^ seed);
    }
  }

  EPH_INLINE uint32_t genUInt32(uint32_t index = 0)
  {
    EPH_ASSERT(index < (uint32_t)eMaxRNGs);
    return m_rng[index].genUInt32();
  }

  EPH_INLINE float genFloat(uint32_t index = 0)
  {
    EPH_ASSERT(index < (uint32_t)eMaxRNGs);
    return m_rng[index].genFloat();
  }

  EPH_INLINE float genFloat(float minfv, float maxfv, uint32_t index = 0)
  {
    EPH_ASSERT(index < (uint32_t)eMaxRNGs);
    return m_rng[index].genFloat(minfv, maxfv);
  }

private:
  RNG m_rng[eMaxRNGs];
};

} // namespace eph
