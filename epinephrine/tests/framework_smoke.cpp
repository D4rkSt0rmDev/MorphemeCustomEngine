// Framework smoke test for the epinephrine core (Module/RootModule/Junction/Path/LimbTransforms).
//
// Build & run (MSVC, from the repo root, with the environment prepared the same
// way as documented in math_smoke.cpp):
//   cl /std:c++14 /EHsc /W4 /I epinephrine/include
//      epinephrine/tests/framework_smoke.cpp
//      epinephrine/src/core/*.cpp /Fe:framework_smoke.exe
//   framework_smoke.exe

#include <cassert>
#include <cstdio>
#include <cstring>

#include "epinephrine/core/Module.h"
#include "epinephrine/core/Junction.h"
#include "epinephrine/core/Path.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/ValueValidators.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/core/SharedEnums.h"

using namespace eph;

namespace
{

//----------------------------------------------------------------------------------------------------------------------
class TestModule : public Module
{
public:
  TestModule(const char* name, Module* owner) :
    Module(0), m_name(name), m_owner(owner), m_numChildren(0)
  {
    memset(m_children, 0, sizeof(m_children));
  }

  void addChild(Module* m)
  {
    m_children[m_numChildren] = m;
    m_childNames[m_numChildren] = m->getClassName();
    m_numChildren++;
  }

  void clearAllData() override { cleared++; }
  void entry() override { entered++; }

  int32_t getNumChildren() const override { return m_numChildren; }
  Module* getChild(int32_t i) const override { return m_children[i]; }
  const char* getChildName(int32_t i) const override { return m_childNames[i]; }
  const Module* getOwner() const override { return m_owner; }
  const char* getClassName() const override { return m_name; }

  const char* m_name;
  Module* m_owner;
  Module* m_children[4];
  const char* m_childNames[4];
  int32_t m_numChildren;
  int cleared = 0;
  int entered = 0;
};

//----------------------------------------------------------------------------------------------------------------------
class TestRoot : public RootModule
{
public:
  TestRoot(Module** modules, uint32_t numModules)
  {
    m_allModules = modules;
    m_numModules = numModules;
    m_moduleEnableStates = new ModuleEnableState[numModules];
    for (uint32_t i = 0; i < numModules; ++i)
    {
      m_moduleEnableStates[i].m_enabled = 0;
      m_moduleEnableStates[i].m_enabledByOwner = true;
      m_allModules[i]->assignManifestIndex((int)i);
    }
  }
  ~TestRoot() { delete[] m_moduleEnableStates; }

  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return ""; }

  void update(float) override { updated++; }
  void feedback(float) override { fedBack++; }
  void initLimbIndices() override {}
  void executeNetworkUpdate(float) override {}
  void executeNetworkFeedback(float) override {}

  int updated = 0;
  int fedBack = 0;
};

} // anonymous namespace

int main()
{
  // --- Module tree + enable/disable -----------------------------------------
  TestModule root("Root", 0);
  TestModule childA("ChildA", &root);
  TestModule childB("ChildB", &root);
  root.addChild(&childA);
  root.addChild(&childB);

  Module* flat[3] = { &root, &childA, &childB };
  TestRoot net(flat, 3);

  net.enable(0);
  assert(net.isEnabled(0) && !net.isEnabled(1));
  assert(root.cleared == 1 && root.entered == 1);
  net.enableModuleAndChildren(0); // re-enable root + both children
  assert(net.isEnabled(1) && net.isEnabled(2));
  assert(childA.entered == 1 && childB.entered == 1);
  net.disableModuleAndChildren(0);
  net.disable(0);
  assert(!net.isEnabled(0) && !net.isEnabled(1));
  net.setCharacter(0); // just exercises the call path
  net.update(1.0f / 60.0f);
  net.feedback(1.0f / 60.0f);
  assert(net.updated == 1 && net.fedBack == 1);

  Module* enabled[3];
  int numEnabled = 0;
  net.enable(1);
  net.getEnabledModules(enabled, numEnabled);
  assert(numEnabled == 1 && enabled[0] == &childA);

  // --- Junction: direct input -----------------------------------------------
  {
    float value = 3.5f;
    float importance = 0.75f;
    Junction* j = Junction::create(1, Junction::directInput);
    j->getEdges()[0].reinit((const char*)&value, &importance);
    float out = 0.0f;
    float imp = j->combineDirectInput(&out);
    assert(out == 3.5f && imp == 0.75f);
    j->destroy();
  }

  // --- Junction: weighted average of two vectors ----------------------------
  {
    Vector3 a(2.0f, 0.0f, 0.0f), b(0.0f, 4.0f, 0.0f);
    float impA = 1.0f, impB = 3.0f;
    Junction* j = Junction::create(2, Junction::average);
    j->getEdges()[0].reinit((const char*)&a, &impA);
    j->getEdges()[1].reinit((const char*)&b, &impB);
    Vector3 out(Vector3::InitZero);
    float imp = j->combineAverage(&out);
    // (2*1 + 0*3)/4 = 0.5 ; (0*1 + 4*3)/4 = 3.0
    assert(fabsf(out.x - 0.5f) < 1e-5f && fabsf(out.y - 3.0f) < 1e-5f);
    assert(imp > 0.0f && imp <= 1.0f);
    j->destroy();
  }

  // --- Junction: winner takes all -------------------------------------------
  {
    float va = 10.0f, vb = 20.0f;
    float impA = 0.4f, impB = 0.6f;
    Junction* j = Junction::create(2, Junction::winnerTakesAll);
    j->getEdges()[0].reinit((const char*)&va, &impA);
    j->getEdges()[1].reinit((const char*)&vb, &impB);
    float out = 0.0f;
    float imp = j->combineWinnerTakesAll(&out);
    assert(out == 20.0f && fabsf(imp - 0.6f) < 1e-6f);
    j->destroy();
  }

  // --- Junction: priority blending of quats ---------------------------------
  {
    Quat qIdentity, q90;
    qIdentity.identity();
    q90.fromAxisAngle(Vector3(0, 1, 0), PI_OVER_TWO);
    float impA = 1.0f, impB = 0.5f; // later input blends over with 0.5
    Junction* j = Junction::create(2, Junction::priority);
    j->getEdges()[0].reinit((const char*)&qIdentity, &impA);
    j->getEdges()[1].reinit((const char*)&q90, &impB);
    Quat out;
    out.identity();
    float imp = j->combinePriority(&out);
    assert(imp > 0.99f);
    // halfway between identity and 90 degrees about Y -> 45 degrees
    Vector3 v = out.rotateVector(Vector3(1, 0, 0));
    assert(fabsf(v.x - v.z) < 0.02f && fabsf(v.x - 0.7071f) < 0.02f);
    j->destroy();
  }

  // --- Path: circle point + clampAngle ---------------------------------------
  {
    Matrix34 basis;
    basis.identity();
    Path p;
    p.setup(basis, 2.0f);
    Vector3 pt;
    p.point(0.0f, pt); // angle 0 -> +Y of basis
    assert(fabsf(pt.x) < 1e-4f && fabsf(pt.y - 2.0f) < 1e-3f);
    assert(fabsf(Path::clampAngle(-0.5f) - (2.0f * PI - 0.5f)) < 1e-4f);
  }

  // --- LimbTransforms ---------------------------------------------------------
  {
    LimbTransform t;
    t.createFromUpAlignedByForward(Vector3(0, 1, 0), Vector3(0, 0, 1), Vector3(1, 2, 3));
    assert((t.upDirection() - Vector3(0, 1, 0)).magnitudeSquared() < 1e-4f);
    assert((t.frontDirection() - Vector3(0, 0, 1)).magnitudeSquared() < 1e-4f);
    assert((t.translation() - Vector3(1, 2, 3)).magnitudeSquared() < 1e-6f);
    t.alignUpDirectionWith(Vector3(1, 0, 0));
    assert((t.upDirection() - Vector3(1, 0, 0)).magnitudeSquared() < 1e-3f);
  }

  // --- DebugDraw --------------------------------------------------------------
  {
    LimbControlAmounts amounts;
    amounts.setToZero();
    amounts.setControlAmount(stepControl, 1.0f);
    Vector3 c = convertControlAmountsToDefaultColour(amounts);
    Vector3 stepCol = getDefaultColourForControl(stepControl);
    assert((c - stepCol).magnitudeSquared() < 1e-5f);
    assert(strcmp(getDebugControlTypeName(stepControl), "Step") == 0);
  }

  // --- DimensionalScaling ------------------------------------------------------
  {
    DimensionalScaling ds;
    ds.setToDefault();
    ds.m_distScale = 2.0f;
    ds.m_massScale = 8.0f;
    ds.m_timeScale = 0.5f;
    assert(fabsf(ds.scaleDist(1.0f) - 2.0f) < 1e-6f);
    assert(fabsf(ds.scaleForce(1.0f) - (8.0f * 2.0f / 0.25f)) < 1e-3f);
  }

  std::printf("framework_smoke: all checks passed\n");
  return 0;
}
