#include "formations.h"
#include <argos3/core/utility/configuration/argos_exception.h>
#include <fstream>
#include <sstream>

TShow LoadShow(const std::string& str_path) {
   std::ifstream cIn(str_path);
   if(!cIn) THROW_ARGOSEXCEPTION("Can't open formations file \"" << str_path << "\"");
   TShow tShow;
   std::string strLine;
   std::getline(cIn, strLine); // header
   size_t unLine = 1;
   while(std::getline(cIn, strLine)) {
      ++unLine;
      if(strLine.empty()) continue;
      std::stringstream cSS(strLine);
      std::string strF, strName, strSlot, strX, strY, strZ;
      if(!std::getline(cSS, strF, ',') || !std::getline(cSS, strName, ',') ||
         !std::getline(cSS, strSlot, ',') || !std::getline(cSS, strX, ',') ||
         !std::getline(cSS, strY, ',') || !std::getline(cSS, strZ, ','))
         THROW_ARGOSEXCEPTION(str_path << ":" << unLine << ": expected 6 columns");
      size_t unF = std::stoul(strF), unSlot = std::stoul(strSlot);
      if(unF >= tShow.size()) tShow.resize(unF + 1);
      SFormation& sF = tShow[unF];
      sF.Name = strName;
      if(unSlot >= sF.Slots.size()) sF.Slots.resize(unSlot + 1);
      sF.Slots[unSlot].Set(std::stod(strX), std::stod(strY), std::stod(strZ));
   }
   if(tShow.empty()) THROW_ARGOSEXCEPTION(str_path << ": no formations");
   return tShow;
}
