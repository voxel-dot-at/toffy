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
#ifndef __toffy_CONTROLLER_HPP__
#define __toffy_CONTROLLER_HPP__

// P2-7: the run thread is a std::thread. <boost/thread.hpp> is gone, and with
// it the requirement that anything including this header link Boost.Thread.
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <toffy/filterbank.hpp>
#include <toffy/config_report.hpp>
#include <toffy/frame.hpp>
#include <toffy/common/plugins.hpp>  // P2-10: getLoadedFilters() returns the loader's handle list

namespace toffy {

/**
 * @brief Type name of the filter whose presence makes the controller pump the
 *        HighGUI event loop.
 *
 *  `Controller::loopFilters()` has to call `cv::waitKey()` while the pipeline
 *  runs, or any OpenCV window it spawned stops redrawing and the whole loop
 *  looks wedged. It decides whether to pump by counting filters of this type in
 *  the bank -- and until `P2-9` it got the string by including
 *  `<toffy/viewers/imageview.hpp>`, which made `modules/core` depend on the
 *  viewers module (and link it) for one identifier.
 *
 *  Core owns the name now. The cost of duplicating a string is drift, so
 *  `tests/test_layering.cpp` pins this against `ImageView::id_name` and fails if
 *  they ever disagree.
 *
 *  `inline constexpr` rather than `const`: a plain `const std::string` at
 *  namespace scope has internal linkage, so every translation unit that included
 *  it got its own copy and its own static initialiser. See also `P2-9` on
 *  `btaFrame.hpp`.
 */
inline constexpr const char* const guiViewerTypeName = "imageview";

/**
 * @brief toffy controller
 * @ingroup Core
 *
 * This class provides access to toffy actions and objects. It is an interface
 * for every ui that allows to control toffy.
 * It contains the base filterBank and the Frame container with which is defined
 * and toffy instance.
 *
 * @todo Forse constructor with Player instance. Player is the basic ui and
 * should be present, among others.
 *
 * @todo If we want methods to simple run filter without changing the backward
 * flag, we should add them, to allow users to set this flag differently for +
 * each capturer. Now it can be done because we set and remove a in-Frame data
 * flag.
 *
 *
 */
class Controller
{
   public:
    /**
     * @brief Possible states of toffy as whole.
     *
     * `P2-13`: `CERROR` is renamed `ERROR`, because an enumerator that only
     * compiles next to a `C` prefix reads like a leftover and every caller has to
     * guess that the `C` means "controller". `CERROR` stays as an alias of the same
     * value for one release. The values are written out explicitly from here on and
     * are frozen: `getState()` hands integers back to code compiled against an older
     * header, so renumbering would relabel that data with nothing to observe.
     *
     * Deprecation here is documented, not enforced. C++ has no
     * `[[deprecated]]`-on-enumerator syntax: `enum { [[deprecated]] X = 1 };` is a
     * parse error, not a warning, and it is one on every toolchain this library has
     * to build on -- measured on gcc 7.5.0 / aarch64 (the `aarch64` target floor,
     * `-std=c++14` and `-std=c++17`) and on gcc 13.3 / x86-64 host (`c++11`, `c++14`,
     * `c++17`). The `[[deprecated]]` inline alias `Frame::getSertMatPtr()` kept in
     * `P2-11` works because that one is a function, and functions can carry it.
     *
     * So the aliases below get a comment instead of an attribute, and dropping them
     * is a source break somebody has to decide on deliberately rather than a warning
     * that quietly goes out. The alias shape itself is not the risk: it parses and
     * compiles clean under `-Wall -Wextra -pedantic` on both compilers, back to
     * `-std=c++98`.
     *
     * `START_FW`, `STEP_FW` and `START_BW` have been unreachable since `P2-6`
     * collapsed the four run methods into `run(state, singleStep)`: the only calls
     * pass `FORWARD` or `BACKWARD`, and the only other places those three names
     * occurred were `isRunning()`'s list and tests asserting about them. They are
     * aliased to the state each one names rather than deleted, because deleting a
     * public enumerator is a source break for code this repository cannot see.
     *
     * They were not harmless where they were. Each held its own ordinal, so
     * `START_BW` was reachable through the public `run(state, singleStep)` and
     * `isRunning(START_BW)` said true, while both `run()`'s `newState == BACKWARD`
     * test and the loop's `_state == BACKWARD` test said false: the loop ran, the
     * `"backward"` frame flag was never set, and the caller got forward motion with
     * the loop believing it was mid-backward-run. One backward value removes that
     * class of divergence instead of documenting around it. The canonical ordinals
     * (`IDLE`, `FORWARD`, `BACKWARD`, `ERROR`) are unchanged by this; a caller
     * compiled against the older header hands back `4`, which is no longer any
     * state's value, and `isRunning(4)` is false -- the run does not start, which is
     * visible, rather than running the wrong way, which is not. See
     * `ControllerStateNames.UnreachableStatesAreAliasesOfWhatTheyName`.
     */
    enum state
    {
        IDLE = 0,
        FORWARD = 2,
        BACKWARD = 5,
        ERROR = 0xff,

        /// @deprecated unreachable since `P2-6`, and now aliases of the state each
        /// name (`P2-13b`). Kept so code this repository cannot see still compiles.
        START_FW = FORWARD,
        STEP_FW = FORWARD,
        START_BW = BACKWARD,
        CERROR = ERROR  ///< deprecated alias of `ERROR` (`P2-13a`)
    };

    Controller();

    virtual ~Controller();

    /**
     * @brief Starts filtering in loop in a separated thread.
     * @return True on success, false if failed.
     */

    /**
     * @brief the one implementation behind forward/backward/stepForward/stepBackward
     *
     * P2-6. Those four were ~90% the same code -- look up the parallelFilters,
     * init and start them, set the state, spawn the loop, join -- which is four
     * places for the same thread-lifecycle bug to hide (finding A12 was one of
     * them, in stop()). The two real differences are the state and whether the
     * bank runs on the calling thread once or on a worker until stop().
     */
    bool run(state newState, bool singleStep);

    bool forward();
    /**
     * @brief Same as forward but set the backward flag for all capturers.
     * @return True on success, false if failed.
     *
     * @todo Now this flag is in the frame. Move to set the flag in
     * CapturerFilter. Create and use getAllCaptureres and set flag.
     */
    bool backward();

    /**
     * @brief Does a single iteration for all instanciate filters.
     * @return True on success, false if failed.
     */
    bool stepForward();

    /**
     * @brief Same as stepForward but setting the frame backward flag
     * @return True on success, false if failed.
     *
     * @todo
     */
    bool stepBackward();

    /**
     * @brief Just stop filtering if running in thread
     * @return True on success, false if failed.
     */
    bool stop();

    /**
     * @brief Getter for the toffy state
     * @return The toffy running state
     */
    Controller::state getState() { return _state; }

    /**
     * @brief const form of getState() -- X5.
     *
     * The non-const one above is what every existing caller binds to, and it stays
     * so: a member function's const-ness is part of its mangled name, so replacing
     * it would remove a symbol, not add one. This overload exists because
     * `Player` and any read-only wrapper can only hand out a `const Controller`,
     * and asking "is it running?" is the one question that has no business needing
     * write access. `_state` is already `std::atomic`, so the read is well defined
     * from another thread.
     */
    Controller::state getState() const { return _state; }

    /**
     * @brief A read-only, point-in-time view of the blackboard, safe to take from
     * any thread. X5.
     *
     * WHY. `getFrame()` hands out the live blackboard. That is correct for the
     * pipeline thread and a data race for any other: the old HTTP layer did
     * `_c->f.hasKey("cloud")` and `_c->f.getData("cloud")` straight from a request
     * handler while the pipeline was writing the same maps, and `std::unordered_map`
     * concurrent with a writer is not a slow read, it is undefined behaviour -- a
     * rehash during a lookup does not return wrong data, it walks a table that is
     * being rebuilt. A remote UI cannot be written correctly against `getFrame()`.
     *
     * WHAT THIS IS. `Frame`'s copy is the slot table: three maps of `boost::any`,
     * where the interesting values are `shared_ptr`s (`matPtr`, the cloud types).
     * Copying it is cheap -- tens of entries, no pixel data -- and it is atomic
     * with respect to the pipeline in the only sense that matters: the caller
     * receives a map that was complete at one instant, never one mid-insert.
     *
     * WHAT THIS IS NOT. It does not freeze pixels. The snapshot shares the same
     * `cv::Mat` objects as the pipeline, so a filter that draws into a Mat in place
     * (`getOrInsertMatPtr` then `cv::circle`/`putText`, which the viewer and overlay
     * filters do) mutates what a reader already holds. A snapshot is a consistent
     * *set of slots*, not an immutable image; if a given slot must be frozen, copy
     * the Mat out of the snapshot (`snap->getMatPtr(k).clone()`).
     *
     * WHEN IT PUBLISHES. At the end of each pipeline iteration in `loopFilters()`
     * and after the single iteration of `loopFiltersOnce()`, so a reader sees whole
     * frames: never a frame where a filter has run and the next has not. The very
     * first snapshot is published by the constructor, so the return value is never
     * null. Publication costs one Frame copy per frame, which is noise next to what
     * any filter does.
     *
     * The returned `shared_ptr<const Frame>` keeps the snapshot alive independently
     * of the Controller: it stays valid after the pipeline moves on, and (unlike a
     * reference into `f`) after the Controller is destroyed.
     */
    std::shared_ptr<const Frame> frameSnapshot() const;

    /**
     * @brief How many snapshots have been published. X5.
     *
     * Lets a reader tell whether the pipeline advanced since it last looked without
     * diffing two frames, and lets the tests prove publication actually happens
     * rather than a snapshot aliasing the live frame.
     */
    unsigned long long snapshotCount() const;

    /**
     * @brief is this state one that the run loop should keep running for?
     *
     * P2-6. The run loop used to be `while (_state > Controller::IDLE)`, which
     * reads as "anything but idle" and is not: `ERROR = 0xff` is the largest
     * value in the enum, so an error state is greater than IDLE and the loop
     * spins forever instead of leaving. Nothing in toffy or either consumer ever
     * assigns ERROR, so this has never been observed -- but the enumerator is
     * public API, so the first person to use it would get a hang.
     *
     * Written as an explicit list rather than a range so that reordering the
     * enumerators cannot silently change what the loop does -- which is the same
     * class of accident the comparison just removed. The list is two long because
     * there are two things that are a run (`P2-13b`); the retired `START_*`/`STEP_*`
     * spellings arrive here as the same values and need no separate entry.
     */
    static bool isRunning(state s) { return s == FORWARD || s == BACKWARD; }

    /**
     * @brief Allows saving the filters public runtime configuration values in
     * a toffy configFile.
     * @param fileName Path and name of the file to save.
     *
     * The runtime configuration file is usefull for importing exporting
     * configuration when doing changes in files. This file will not complete to
     * load all the filters and config as the configFile
     * (startUp configs, global, etc data are missing). But will overwrite it
     * when the config is loaded.
     *
     */
    void saveRunConfig(std::string fileName);

    /**
     * @brief Loads a runtime config file and does an updateConfig for each root
     * node (filter).
     *
     * @param configFile Path and name of the file.
     @return the result integer documented on toffy::Filter::loadConfig (A23): > 0 applied, 0 nothing applied which is NOT an error, < 0 failed.
     */
    int loadRuntimeConfig(const std::string& configFile);

    void loadPlugins(const boost::property_tree::ptree& pt);

    void loadPlugin(std::string lib);

    int loadConfigFile(const std::string& configFile);

    int loadConfig(const boost::property_tree::ptree& pt);

    /**
     * @brief Load a pipeline config and report the reasons anything was rejected.
     * X5 / A23. See the note on FilterBank::tryLoadFileConfig for why these are new
     * names rather than new return types.
     */
    ConfigReport tryLoadConfigFile(const std::string& configFile);

    /** @brief In-memory form of tryLoadConfigFile(). */
    ConfigReport tryLoadConfig(const boost::property_tree::ptree& pt);

    /**
     * @brief Apply a runtime config and report what could not be applied.
     *
     * Reports the case the legacy version only logged: a top-level node naming a
     * filter that is not registered, whose settings are then silently not applied.
     * It reports what each filter returned: `updateConfig()` now yields the same result
     * integer as `loadConfig()` (A23), so a filter that failed to apply the new values
     * or deliberately applied nothing is distinguishable in the report.
     */
    ConfigReport tryLoadRuntimeConfig(const std::string& configFile);

    /**
     * @brief the dlopen() handles of the plug-ins this process has loaded
     *
     * P2-10: these used to live in `Controller::_loads`. They now belong to
     * `toffy::commons::plugins`, which is the single loader and therefore the
     * single owner -- `FilterBank` had a second copy of the loop that threw its
     * handles away entirely. The return type is unchanged.
     */
    const std::vector<void*>& getLoadedFilters() const
    {
        return toffy::commons::plugins::loadedHandles();
    }

    /**
     * @brief the base and unique object container this Controller runs on
     *
     * Was the public data member `f`. P2-9 made it private: `Player` both wraps
     * `Controller` and handed it out via `getController()`, so the facade
     * protected nothing and any caller could reseat the frame under it.
     */
    Frame& getFrame() { return f; }

    /**
     * @brief read-only view of the frame, for const callers
     *
     * `Player::hasKey()` and friends are const and hold a const Controller, so
     * they need this; without it P2-9 would have had to make them non-const, which
     * is a wider change than the one being made.
     */
    const Frame& getFrame() const { return f; }

    /**
     * @brief the root FilterBank, or null before the pipeline is built
     *
     * Was the public data member `baseFilterBank` (P2-9). Prefer this accessor:
     * assigning to the member was a way to reseat the root bank without the
     * Controller's knowledge, and the ownership story below only holds if the
     * Controller is the only thing that ever assigns it.
     */
    const std::shared_ptr<FilterBank>& baseBank() const
    {
        return baseFilterBank;
    }

   private:
    // P2-9: these two used to be public data members. `Player` wraps `Controller`
    // and also hands it out through `getController()`, so a public member meant the
    // facade protected nothing: any caller could reseat the root bank or the frame
    // underneath a running Controller. Making them private is a source change for
    // external code and not an ABI change -- the object layout is identical, which
    // is why this can land inside major 2. Measured before doing it: neither member
    // is referenced by toffy-oatpp or the camera-stack application; the only external users
    // were Player (which has baseBank()/getFrame()) and toffy's own tests.

    /**
     * @brief keeps instance of the root FilterBank
     *
     * A shared_ptr since P2-5, because the Controller really is the owner: the
     * root bank is created here and nobody else is ever handed it. ~Controller
     * used to release it with FilterFactory::deleteFilter(baseFilterBank->id()),
     * i.e. by asking a process-wide registry to `delete` an object this object
     * owned -- which released it only while the registry still knew the name,
     * and destroyed it while any other holder of the pointer was still using
     * it. Letting the FilterPtr go is now the teardown, and the bank's own
     * children go with it.
     *
     * `->`, `== nullptr` and `.get()` all behave as they did with the raw
     * member. Code that assigned the member to a `FilterBank*` needs `.get()`.
     */
    std::shared_ptr<FilterBank> baseFilterBank;
    Frame f;  ///< base and unique object container

    /**
     * @brief thread to run the toffy filtering
     *
     * Joinable between a forward()/backward() that started it and the next
     * stop() -- or, when loopFilters() ended the run itself by putting the state
     * back to IDLE, between that and whatever comes next. The run methods join it
     * before starting a new one: assigning over a joinable std::thread calls
     * std::terminate(), where boost::thread at BOOST_THREAD_VERSION 2 silently
     * detached the old worker.
     */
    std::thread _thread;
    /**
     * @brief running state of toffy
     *
     * `std::atomic` since P2-6. It is written by `stop()` and `run()` on the
     * caller's thread and read every iteration by `loopFilters()` on the worker,
     * with no lock anywhere between them -- it used to be a plain `state`, and
     * ThreadSanitizer reported the pair (controller.cpp `stop()` vs `loopFilters()`)
     * as soon as anything exercised them, which nothing did until the P2-6 tests.
     * A non-atomic flag here is not theoretical: the compiler may hoist the read
     * out of the loop, so `stop()` is ignored and the worker never exits.
     *
     * Layout-compatible with the plain enum (same size and alignment), so this is
     * not an ABI change -- but it is a header change, so everything including
     * controller.hpp must be recompiled.
     */
    std::atomic<state> _state;
    // P2-10: `std::vector<void*> _loads` used to sit here. The plug-in handles
    // now have one owner, toffy::commons::plugins -- see getLoadedFilters().

    void loopFilters();
    void loopFiltersOnce();

    /**
     * @brief Publish the current frame as the newest snapshot. X5.
     *
     * Called from the pipeline thread only. The Frame copy is made *outside* the
     * lock: it is the part that touches the pipeline's own data, and the pipeline
     * must not queue behind a reader for it. Holding `publishMtx` covers a pointer
     * assignment and a counter increment, so a reader's critical section is a
     * shared_ptr copy.
     */
    void publishFrame();

    /// Newest published snapshot. Guarded by `publishMtx`, read as a whole pointer.
    std::shared_ptr<const Frame> published;
    /// Guards `published` and `publishedCount`. Not held across the Frame copy.
    mutable std::mutex publishMtx;
    unsigned long long publishedCount = 0;
};
}  // namespace toffy

#endif  // __toffy_CONTROLLER_HPP__
