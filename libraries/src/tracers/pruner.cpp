#include <toffy/tracers/pruner.hpp>
#include <toffy/logging.hpp>

#include <opencv2/imgproc/types_c.h>
#include <opencv2/highgui.hpp>

#include <iostream>

namespace {

/// One channel per translation unit, named `toffy.tracers.Pruner`. It inherits from its parent and from
/// the root, so this layer -- or this file inside the layer -- can be turned up without turning
/// the process up with it. The pointer is cached because `getLogger()` takes the channel-table
/// lock, and the function-local static keeps it clear of static-initialisation order. The name
/// is deliberately not `channel()`: a class in this file with a `channel()` method would shadow
/// it and the calls would silently bind to the member.
const toffy::log::logger& log_channel()
{
    static const toffy::log::logger* lg = &toffy::log::getLogger("toffy.tracers.Pruner");
    return *lg;
}

}  // namespace


using namespace cv;
using namespace std;
//using namespace rapidjson;

Pruner::Pruner() : slack(0), factor(1.0) { Debugging = true; }

Pruner::~Pruner() {}


void Pruner::prune(const Segments& in, Segments& out)
{
    vector<RasterPoint*> pts;
    in.points(pts);

    log_channel().debug() << "PRUNING " << in.size();

    for (size_t i = 0; i < pts.size(); i++) {
        RasterPoint& rp = *pts[i];

        if (rp.type == inLine) continue;

        if (rp.type == crossingPoint) {
            vector<RasterSegment*>::iterator segIter = rp.segs.begin();
            while (segIter != rp.segs.end()) {
                RasterSegment& seg = **segIter;
                if (seg.isLeaf() && seg.len <= (rp.thick * factor + slack)) {
                    seg.pruned = true;

                } else {
                    seg.pruned = false;
                    out.push_back(*segIter);
                }
                segIter++;
            }
        }
    }
    log_channel().debug() << "PRUNED " << out.size();
}
