/*
   Copyright 2012-2021 Simon Vogl <svogl@voxel.at> VoXel Interaction Design - www.voxel.at

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

       http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.
*/
#pragma once

#include <toffy/capture/capturerFilter.hpp>

namespace toffy {
namespace capturers {

/**
 * @brief reads in csv files
 * @ingroup Capturers
 *
 */
class CSVSource : public CapturerFilter {

public:
    static const std::string id_name; ///< Filter identifier

    CSVSource();

    virtual ~CSVSource();

    virtual int loadConfig(const boost::property_tree::ptree& pt);

    /**
     * @brief The reason that `loadConfig()`'s `0` has no room for.
     *
     * `loadConfig()` rejects a bad `options/amplPattern` / `options/depthPattern` by
     * logging a real explanation and returning `0`. That sentence reaches the log and
     * nowhere else: the bank, the Controller and any UI see "0". This override is what
     * making `Filter::tryLoadConfig` virtual buys -- it calls through to the base for
     * the legacy conversion (so `0`-is-a-warning stays defined in exactly one place)
     * and then puts the explanation into the report.
     *
     * Re-checking rather than remembering is deliberate: `loadConfig()` keeps the
     * previous pattern when it rejects a new one, so the requested value survives only
     * in the property tree. `validSequencePattern()` is the same single validator
     * (`P3-6` unified the two copies that used to exist), so the two paths cannot
     * disagree about what is valid.
     */
    toffy::ConfigReport tryLoadConfig(
        const boost::property_tree::ptree& pt) override;

    virtual boost::property_tree::ptree getConfig() const;

    virtual int updateConfig(const boost::property_tree::ptree &pt);

    virtual bool filter(const Frame& in, Frame& out);

    virtual int connect();
    virtual int disconnect();
    virtual bool isConnected();

    virtual bool playback() const {return true;}

    virtual int loadPath(const std::string &newPath);

    static Filter* creator() { return new CSVSource();}

private:
    // frame size data
    int width, height;
    std::string _amplPattern, _depthPattern, _out_depth, _out_ampl,
        _out_mf, _out_it,
        _out_fc, _out_ts,
        _out_mt, _out_lt, _out_gt;
std::vector<int> fcs;
int sequence; 
bool useSequence;
  void loadDepth(Frame& frame, cv::Mat& depth);
  void loadAmpl(Frame& frame, cv::Mat& ampl);
};

} // capturers
} // toffy
