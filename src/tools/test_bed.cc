// Copyright (c) 2018, ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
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
// Author: Johannes L. Schoenberger (jsch-at-demuc-dot-de)
#include <iostream>

#include "util/logging.h"
#include "util/misc.h"

#include "util/geo_conversion.h"

using namespace colmap;

int main(int argc, char** argv) {
  InitializeGlog(argv);
  PrintHeading1("Test bed");
  
  // test GPS
  GeoConversion geoconver(32, true);
  std::vector<Eigen::Vector3d> pos_wgs84; // latitude, longtitude, altitude
  pos_wgs84.emplace_back(54.465821, 10.202232, 3.482245);
  pos_wgs84.emplace_back(54.465821, 10.202225, 3.463287);
  pos_wgs84.emplace_back(54.465822, 10.202219, 3.44893);
  pos_wgs84.emplace_back(54.465822, 10.202213, 3.470707);
  pos_wgs84.emplace_back(54.465822, 10.202206, 3.441471);

  std::vector<Eigen::Vector3d> pos_utm;

  for(Eigen::Vector3d& pos: pos_wgs84){
    pos_utm.emplace_back(geoconver.WGS84ToUTM(pos(0), pos(1), pos(2)));
  }
  for(Eigen::Vector3d& pos: pos_utm){
    std::cout << "distance: " << (pos - pos_utm[0]).norm() << std::endl;
  }

}