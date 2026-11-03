#ifndef FORMATIONS_H
#define FORMATIONS_H

#include <argos3/core/utility/math/vector3.h>
#include <string>
#include <vector>

using namespace argos;

/* A drone show: an ordered list of formations, each an ordered list of slots.
 * Formation 0 is the launch pad, i.e. the drones' initial positions.
 * Slot i of every formation is the preassigned target of drone i. */
struct SFormation {
   std::string Name;
   std::vector<CVector3> Slots;
};

typedef std::vector<SFormation> TShow;

/* Loads a CSV with header "formation,name,slot,x,y,z". Throws on error. */
TShow LoadShow(const std::string& str_path);

#endif
