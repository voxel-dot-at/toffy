/*
   Copyright 2018 Simon Vogl <svogl@voxel.at>
                  Angel Merino-Sastre <amerino@voxel.at>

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

#include <iostream>
#include <iomanip>

#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>


#include <toffy/filter_helpers.hpp>
#include <toffy/btaFrame.hpp>
#include <toffy/cam/cameraParams.hpp>

#include <toffy/detection/detectedObject.hpp>
#include <toffy/detection/blobs.hpp>
#include <toffy/logging.hpp>



#ifdef toffy_DEBUG
static const bool dbgShape=true;
static const bool dbg=false;
#else
static const bool dbgShape=false;
static const bool dbg=false;
#endif

using namespace std;
using namespace cv;
using namespace toffy;
using namespace toffy::detection;


// helpers for depth (meters) vs. xyz planes
#define meters2Plane(meters) (xyzMode ? ((meters)*1000) : (meters))


std::size_t Blobs::_filter_counter = 1;
const std::string Blobs::id_name = "blobs";

Blobs::Blobs(): Filter(Blobs::id_name,_filter_counter),
    in_img("fg"), in_ampl("ampl"), out_blobs("blobs"),
    _minSize(40), _morphoSize(1), _morphoIter(1), _morphoType(0),
    refineBlobs(false), _morpho(false), sharpenEdges(false),
    _filterInternals(true), cam(0)
{
    _filter_counter++;
}

Blobs::~Blobs() {}


int Blobs::updateConfig(const boost::property_tree::ptree &pt) {
    toffy::log::debug() << __FUNCTION__ <<  " " << id();

    using namespace boost::property_tree;

    Filter::updateConfig(pt);

    in_img = pt.get<string>("inputs.img",in_img);
    out_blobs = pt.get<string>("outputs.blobs",out_blobs);

    xyzMode = in_img != "depth";
    toffy::log::debug()
        << __FUNCTION__ << " " << id() << " xyzMode " << xyzMode;

    _minSize = pt.get<int>("options.minSize", _minSize);

    //amplFilter = pt.get<bool>("options.amplFilter", amplFilter);
    //minAmpl = pt.get<int>("options.minAmpl", minAmpl);

    refineBlobs = pt.get<bool>("options.refineBlobs", refineBlobs);
    _morpho = pt.get<bool>("options.morpho", _morpho);
    _morphoSize = pt.get<int>("options.morphoSize", _morphoSize);
    _morphoIter = pt.get<int>("options.morphoIter", _morphoIter);
    _morphoType = pt.get<int>("options.morphoType", _morphoType);

    sharpenEdges = pt.get<bool>("options.sharpenEdges", sharpenEdges);
    _filterInternals = pt.get<bool>("options.filterInternals", _filterInternals);
    return 1;  // applied (A23: updateConfig reports a result)
}

boost::property_tree::ptree Blobs::getConfig() const {
    boost::property_tree::ptree pt;

    pt = Filter::getConfig();

    pt.put("inputs.img", in_img);
    pt.put("outputs.blobs", out_blobs);

    pt.put("options.minSize", _minSize);

    //pt.put("options.amplFilter", amplFilter);
    //pt.put("options.minAmpl", minAmpl);

    pt.put("options.refineBlobs", refineBlobs);
    pt.put("options.morpho", _morpho);
    pt.put("options.morphoSize", _morphoSize);
    pt.put("options.morphoIter", _morphoIter);
    pt.put("options.morphoType", _morphoType);

    pt.put("options.sharpenEdges", sharpenEdges);
    pt.put("options.filterInternals", _filterInternals);

    return pt;
}

bool Blobs::filter(const toffy::Frame& in, toffy::Frame& out)
{
    unsigned int fc;
    try {
        fc = in.getUInt(btaFc);
    } catch(const boost::bad_any_cast &) {
        toffy::log::warning() <<
                                      "Could not cast input " << btaFc;
        return false;
    }
    matPtr inImg;
    try {
        inImg = in.getMatPtr(in_img);
    } catch(const boost::bad_any_cast &) {
        toffy::log::warning() <<
                                      "Could not cast input " << in_img <<
                                      ", filter  " << id() <<" not applied.";
        return true;
    }
    if (!cam && !xyzMode) {
        if (in.hasKey(CAM_SLOT)) {
            cam = boost::any_cast<cam::CameraPtr>(in.getData(CAM_SLOT));
            toffy::log::debug() << "CAM found " << cam->name;
        } else {
            toffy::log::warning() << __FUNCTION__ << " " << id()
                                       << " NO cameraPtr found in Frame!";
            return false;
        }
    }
    matPtr ampl;
    try {
        ampl = in.getMatPtr(in_ampl);
    } catch(const boost::bad_any_cast &) {
        toffy::log::warning() <<
                                      "Could not cast input " << in_ampl <<
                                      ", filter  " << id() <<" not applied.";
        return true;
    }

    DetObjectsPtr blobs;
    try {
        blobs = boost::any_cast<DetObjectsPtr >(out.getData(out_blobs));
        blobs->clear();
    } catch(const boost::bad_any_cast &) {
        toffy::log::warning() << "Could not find object vector. Initializing it";
        blobs.reset(new std::vector<DetectedObject*>);
        //return true;
    }
    blobs->clear();

    findBlobs(in, *inImg, *ampl, fc, *blobs);

    out.addData(out_blobs, blobs);

    toffy::log::debug() << id() << ": blobs saved into " << out_blobs
                        << " size  =" << blobs->size();
    return true;
}


void Blobs::findBlobs(const Frame& frame, cv::Mat& img, cv::Mat& ampl, int fc, std::vector<DetectedObject*>& detObj)
{
    UNUSED(ampl);
    bool dbg = false;
    // toffy::log::debug() << __FILE__ << ": " <<__FUNCTION__;
    matPtr mx,my,mz;
    if (xyzMode) {
        mx = frame.getMatPtr("x");
        my = frame.getMatPtr("y");
        mz = frame.getMatPtr("z");
    }

    //Filter
    Mat m = img.clone();

    // Convert to 8bit
    double max, min;
    cv::minMaxLoc(m, &min, &max);
    m.convertTo(m,CV_8U,255.0/(max-min),-255.0*min/(max-min));

    if (dbg) { 
        toffy::log::debug() << "minmax " << min << ", " << max;
        imshow("m2 " , m);
    }
    //Apply the optional morphology operation
    if (_morpho) {
        Mat element = getStructuringElement( MORPH_RECT, Size( 2*_morphoSize + 1, 2*_morphoSize+1 ), Point( _morphoSize, _morphoSize ) );
        morphologyEx( m, m, _morphoType, element, Point(-1,-1),_morphoIter);

        /*Mat edges;
    Canny( m, edges, 50, 50*2, 3 );
    int morph_size = 0;
    Mat element = getStructuringElement( MORPH_RECT, Size( 2*morph_size + 1, 2*morph_size+1 ), Point( morph_size, morph_size ) );
    morphologyEx( edges, edges, MORPH_CLOSE, element, Point(-1,-1),3 );
    //dilate(edges,edges);
    //cv::copyMakeBorder(edges, edges, 1, 1, 1, 1, cv::BORDER_CONSTANT,Scalar(1));
    //if (dbg) imshow("edges " , edges);
    m.setTo(0,edges);
    if (dbg) imshow("edges " , edges);
    //cvv::showImage(edges, CVVISUAL_LOCATION, "edges");*/
    }

    //Find the blobs contours
    vector<vector<Point> > contours;
    vector<Vec4i> hierarchy;
    findContours(m, contours, hierarchy, RETR_CCOMP, CHAIN_APPROX_NONE);

    //Shows all found contours
    if (dbg) {
        Mat imgCopy(img.size(),CV_8UC3, Scalar(0,0,0));
        RNG rng(12345);
        for (size_t i = 0; i < contours.size(); i++) {
            if ( hierarchy[i][3] == -1 ) {
                Scalar color = Scalar( rng.uniform(0, 255), rng.uniform(0,255), rng.uniform(0,255) );
                drawContours( imgCopy, contours, i, color, -1, LINE_AA);
            }
        }
        imshow("findBlobs raw", imgCopy);
        //cvv::showImage(imgCopy, CVVISUAL_LOCATION, "detBlobs");
    }

    /*
    for( size_t i = 0; i< contours.size(); i++ )
    vector<Point> contour = contours[i];
    for( size_t j = 1; j< contours.size(); j++ ) {
        vector<Point> contour2 = contours[j];
        for( size_t k = 1; k< contour2.size(); k++ ) {

        }
    }
    {*/

    DetectedObject *obj;
    Moments mu;
    Point2f mc;

    // Was `if (dbg) cout`, with `dbg` a compile-time false unless toffy_DEBUG is defined —
    // which it never is, so this line has never printed in any build this project makes. The
    // log level now does what the flag was standing in for; `dbg` stays, because it also
    // guards the debug imshow() windows below.
    toffy::log::debug() << id() << " Blobs: # = " << contours.size();

    for( size_t i = 0; i< contours.size(); i++ ) {
        mu = moments( contours[i] );
        mc = Point2f( mu.m10/mu.m00 , mu.m01/mu.m00 );

        if ( mc.x != mc.x ) { // skip nan value areas
            //cout << "SKIP nan " << i << " " << mc << " " <<  endl;
            continue;
        }

        //Filter by size
        if ( mu.m00 < _minSize) {
            continue;
        }
        //Filter if has internal holes
        if (_filterInternals && hierarchy[i][3] != -1 ) {
            continue;
        }

        //Create and object for each blob
        obj = new DetectedObject();
        obj->fc = fc;

        obj->massCenter = mc;

        obj-> mo = mu;

        //Moving the massCenter if it is outside or in a hole
        if (pointPolygonTest(contours[i], obj->massCenter, false) < 0 || img.at<float>(obj->massCenter.y,obj->massCenter.x) < .05) {
            obj->massCenter = contours[i][0];
        }

        if (refineBlobs) {
            /*if (amplFilter) {
                Mat im;
                img.copyTo(im, m);
                refineBlob(im, i, obj);
            } else*/
            refineBlob(img, i, obj);

        } else {
            obj->idx = i;
            obj->contour = contours[i];
            obj->contours.reset(new vector<vector<Point> >(contours));
            obj->hierarchy.reset(new vector<Vec4i> (hierarchy));
            obj->mo = mu;
            obj->size = contourArea(contours[i]);
        }

        obj->massCenterZ = img.at<float>(obj->massCenter);

        //obj->massCenter3D = commons::pointTo3D(obj->massCenter, obj->massCenterZ);
        if (xyzMode) {
            cv::Point3d out;
	    cam::pointTo3d(*mx, *my, *mz, obj->massCenter,out);
            obj->massCenter3D = out;
        toffy::log::debug() << "XYZ mass " << i << " " << obj->massCenter3D;
        } else if (cam) {
            cam->pointTo3D(obj->massCenter, obj->massCenterZ, obj->massCenter3D);
        toffy::log::debug() << "CAM mass " << i << " " << obj->massCenter3D;
        } else {

        }

        //adding detected object to the output list
        if(obj->idx >= 0 )
            detObj.push_back(obj);

        if (dbgShape) {
            DetectedObject *o = obj;
            // One record for the whole report line: `cout << setprecision(6);` was a separate
            // stream call, and converting statement-by-statement would have split one BLB
            // record across two log lines. Precision is now part of the record.
            toffy::log::debug() << std::setprecision(6)
                 << "BLB " << o->idx << "\t"
                 << o->massCenter.x << "\t" << o->massCenter.y << "\t"
                 << "mu\t"
                 << o->mo.mu20 << "\t" << o->mo.mu11 << "\t"
                 << o->mo.mu02 << "\t" << o->mo.mu30 << "\t"
                 << o->mo.mu21 << "\t" << o->mo.mu12 << "\t"
                 << o->mo.mu03 << "\t"
                 << "nu\t"
                 << o->mo.nu20 << "\t" << o->mo.nu11 << "\t"
                 << o->mo.nu02 << "\t" << o->mo.nu30 << "\t"
                 << o->mo.nu21 << "\t" << o->mo.nu12 << "\t"
                 << o->mo.nu03;
        }
    }

    // shows blobs after filtering
    if (dbg) {
        Mat imgCopy(img.size(),CV_8UC3, Scalar(0,0,0));
        RNG rng(12345);
        for (size_t i = 0; i < detObj.size(); i++) {
            Scalar color = Scalar( rng.uniform(0, 255), rng.uniform(0,255), rng.uniform(0,255) );
            drawContours( imgCopy, *detObj[i]->contours, detObj[i]->idx, color,
                          FILLED, LINE_AA, *detObj[i]->hierarchy);
            circle( imgCopy, detObj[i]->massCenter, 2, Scalar( 0, 255, 255 ), FILLED, LINE_AA);
        }
        imshow("blobs detttttBlobs", imgCopy);
    }
}

void Blobs::refineBlob(cv::Mat& dist, int fc,
                       toffy::detection::DetectedObject* o)
{
    UNUSED(fc);
    Mat mask(dist.size(), CV_8UC1);

    float dlt=0.025;       // 2.5cm max depth change between pixels

    if (dbg) imshow("dist", dist );
    //cvv::showImage(dist, CVVISUAL_LOCATION, "dist");

    mask.setTo(0);

    cv::copyMakeBorder(mask, mask, 1, 1, 1, 1, cv::BORDER_REPLICATE);

    Mat copyMask = mask.clone();

    floodFill(dist, mask, o->massCenter+Point2f(1.1), Scalar(255), 0, Scalar(dlt), Scalar(dlt), 4 | FLOODFILL_MASK_ONLY | ( 255<<8) );

    if (dbg) imshow("FLOOD", mask );
    //cvv::showImage(mask, CVVISUAL_LOCATION, "FLOOD");

    mask.setTo(0,copyMask);
    Mat m(mask, Rect(1,1,mask.cols-2, mask.rows-2));

    if (dbg) imshow("fmask2", mask );
    if (dbg) imshow("FLOOD2", m );
    //cvv::showImage(mask, CVVISUAL_LOCATION, "fmask2");
    //cvv::showImage(m, CVVISUAL_LOCATION, "FLOOD2");

    vector<vector<Point> > contours;
    vector<Vec4i> hierarchy;
    findContours(m, contours, hierarchy, RETR_CCOMP, CHAIN_APPROX_NONE);

    if (contours.size() > 0) {
        o->idx = 0;
        //Get the right id when small objects are detected in redefine.
        //Looking for the biggest object.
        unsigned int max_size = (int)contours[0].size();
        for( size_t i = 1; i< contours.size(); i++ ) {
            if(max_size < contours[i].size()) {
                max_size = contours[i].size();
                o->idx = i;
            }
        }
        o->contours.reset(new vector<vector<Point> >(contours));
        o->hierarchy.reset(new vector<Vec4i> (hierarchy));

        o->contour = contours[o->idx];

        /*if (dbg) {
            Mat imgCopy(dist.size(),CV_8UC3, Scalar(0,0,0));
            //img.convertTo(imgCopy,CV_GRAY2BGR);
            RNG rng(12345);
            for (size_t i = 0; i < contours.size(); i++) {
            Scalar color = Scalar( rng.uniform(0, 255),
                                    rng.uniform(0,255),
                                    rng.uniform(0,255) );
            drawContours( imgCopy, contours, i, color,
                    FILLED, LINE_AA, hierarchy);
            circle( imgCopy, o->massCenter, 2, Scalar( 0, 255, 255 ),
                    FILLED, LINE_AA);
            }
            imshow("<<<<<", imgCopy);
        }*/

        o->mo = moments( contours[o->idx] );
        o->massCenter = Point2f( o->mo.m10/o->mo.m00 , o->mo.m01/o->mo.m00 );

        /*if (dbg) {
        Mat imgCopy(dist.size(),CV_8UC3, Scalar(0,0,0));
        //img.convertTo(imgCopy,CV_GRAY2BGR);
        RNG rng(12345);
        for (size_t i = 0; i < contours.size(); i++) {
        Scalar color = Scalar( rng.uniform(0, 255), rng.uniform(0,255), rng.uniform(0,255) );
        drawContours( imgCopy, contours, i, color,
                  FILLED, LINE_AA, hierarchy);
        circle( imgCopy, o->massCenter, 2, Scalar( 0, 255, 255 ), FILLED, LINE_AA);
        }
        imshow("qqqqq", imgCopy);
    }*/
    } else {
        o->idx = -1;
    }

}
