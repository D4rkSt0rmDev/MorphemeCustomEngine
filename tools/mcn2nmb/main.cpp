// mcn2nmb — Stage 1 of the standalone .mcn -> .nmb exporter.
// Reads an authored network and emits the ME intermediate XML that the SDK 5.2
// asset compiler (morphemeAssetCompiler_target_LE32.exe) turns into a .nmb.
//
// This first milestone hand-builds a minimal anim network via the SDK's
// morphemeExport library (ME::ExportFactoryXML) to prove the library links and
// emits a valid ME NetworkDefinition XML. Parsing a real .mcn and mapping every
// node type is the follow-on work.
//
// Node typeIDs are stable across morpheme 3.6.2/5.2:
//   9 = Network, 20 = ControlParameter(float), 104 = AnimWithEvents.

#include <stdio.h>
#include <stdarg.h>
#include <string>
#include <stdexcept>
#include "export/mcExportXml.h"

// morphemeExport.lib was built with NM_ENABLE_EXCEPTIONS and references this
// error thrower, but the NMPlatform.lib we link was built without it, so the
// symbol is absent. Provide it here (mangles to ?NMThrowError@@YAXPBDH0ZZ).
void NMThrowError(const char* file, int line, const char* fmt, ...)
{
  char buf[1024];
  va_list ap; va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  fprintf(stderr, "NMThrowError %s:%d: %s\n", file, line, buf);
  throw std::runtime_error(buf);
}

using namespace ME;

static const unsigned int INVALID_PARENT = 0xFFFFFFFFu;

int main(int argc, char** argv)
{
  const char* outXml = (argc > 1) ? argv[1] : "mcn2nmb_out.xml";

  // Wide dest filename for the factory API.
  std::wstring wdest(outXml, outXml + strlen(outXml));

  ExportFactoryXML factory;

  NetworkDefExport* net = factory.createNetworkDef(
    "00000000-0000-0000-0000-000000000001",  // GUID (const char*)
    L"mcn2nmbTest",
    wdest.c_str());

  net->setNetworkWorldOrientation(
    NMP::Vector3(1.0f, 0.0f, 0.0f),   // forward
    NMP::Vector3(0.0f, 0.0f, 1.0f),   // right
    NMP::Vector3(0.0f, 1.0f, 0.0f));  // up

  // --- Network root node (typeID 9) ---
  net->createNode(0, 9, INVALID_PARENT, false, "mainNetwork", true);

  // --- ControlParameter float "scale" (typeID 20) ---
  {
    NodeExport* cp = net->createNode(1, 20, INVALID_PARENT, false, "ControlParameters|scale", true);
    DataBlockExport* db = cp->getDataBlock();
    db->writeFloat(1.0f, "DefaultValue_0");
  }

  // --- AnimWithEvents (typeID 104) ---
  {
    NodeExport* anim = net->createNode(2, 104, 0, false, "AnimationSourceNode", false);
    DataBlockExport* db = anim->getDataBlock();
    db->writeAnimationId(0, "AnimIndex");
    db->writeBool(false, "GenerateAnimationDeltas");
    db->writeBool(false, "Loop");
    db->writeBool(false, "PlayBackwards");
    db->writeBool(false, "PreComputeSyncEventTracks");
    db->writeBool(true,  "DefaultClip_1");
    db->writeFloat(0.0f, "ClipStartFraction_1");
    db->writeFloat(1.0f, "ClipEndFraction_1");
    db->writeInt(0,      "StartEventIndex_1");
    db->writeBool(true,  "DefaultClip_2");
    db->writeFloat(0.0f, "ClipStartFraction_2");
    db->writeFloat(1.0f, "ClipEndFraction_2");
    db->writeInt(0,      "StartEventIndex_2");
  }

  net->setRootNodeNetworkID(2);

  bool ok = net->write();
  factory.destroyNetworkDef(net);

  printf("write() -> %s ; xml=%s\n", ok ? "OK" : "FAIL", outXml);
  return ok ? 0 : 1;
}
