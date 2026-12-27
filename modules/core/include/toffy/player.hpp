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
#pragma once

#include <toffy/config_report.hpp>
#include <toffy/logging.hpp>

#include <toffy/controller.hpp>
#include <toffy/filterfactory.hpp>

namespace toffy {
/**
 * @brief Player is the start point utility for toffy. It keeps the application level objects and allows the creation of you filter through a config file.
 * @ingroup Core
 *
 * Adds the application logic to use toffy
 *
 * @todo Player is the C++ API a control layer has to be built on, and it is not
 * finished as one. The JSON-over-HTTP request objects this note used to complain
 * about were deleted with `Event` (P2-14), and the browser UI that sent them is a
 * separate project now (toffy-oatpp), so nothing in here speaks to a UI at all.
 * What such a layer still cannot get from Player/Controller: why a config was
 * rejected (A23), a frame snapshot that is safe to read while the pipeline runs,
 * and thread-safe run state. Stage X5 of
 * cleanup/plan/controller-extraction.md.
 */
class Player
{
   public:
    /**
     * @brief Constructor that sets the debug filter
     * @param severity minimum severity that will be emitted
     * @param file Flag for logging to a file
     *
     * A creation time we can select the debug level and if we want to save the
     * log to a file. By default the info level is set.
     *
     */
    Player(toffy::log::level severity, bool file);

    // defaults to debug, false
    Player();

    virtual ~Player();

    /**
     * @brief Read the toffy config file and instanciate all filters
     * @param configFile XML file with toffy filters
     @return the result integer documented on toffy::Filter::loadConfig (A23): > 0 applied, 0 nothing applied which is NOT an error, < 0 failed.
     */
    int loadConfig(const std::string& configFile);

    /**
     * @brief Load a pipeline and report WHY anything was rejected. X5 / A23.
     *
     * This is the accessor a remote UI needs: `loadConfig()` returns an `int` whose
     * meaning depends on which of four conventions the code path happens to use,
     * and the reason for a rejection goes to the log and nowhere else. Returns the
     * report; never throws for a configuration problem.
     */
    ConfigReport tryLoadConfig(const std::string& configFile)
    {
        return _controller.tryLoadConfigFile(configFile);
    }

    /**
     * @brief An accessor to the Frame to load data from different sources
     * @param key Data identifier
     * @param data
     */
    void loadData(std::string key, boost::any data);

    /** get the frame object of the underlying controller
     * @return the active frame
     */
    Frame& getFrame() { return _controller.getFrame(); }

    /**
     * @brief Read the blackboard from another thread. X5 -- forwards to
     * Controller::frameSnapshot(), which carries the contract (consistent slot set,
     * shared pixel data, published once per pipeline iteration, never null).
     *
     * This is the accessor the facade is supposed to have had: `getFrame()` is the
     * pipeline thread's view, and a remote UI that reaches through `getController()`
     * for it reproduces the race the deleted HTTP layer had.
     */
    std::shared_ptr<const Frame> frameSnapshot() const
    {
        return _controller.frameSnapshot();
    }

    /** @brief How many frames the pipeline has published (X5). */
    unsigned long long snapshotCount() const
    {
        return _controller.snapshotCount();
    }

    /** @brief The controller's state without needing write access (X5). */
    Controller::state getState() const { return _controller.getState(); }

    /** @brief Read-only view of the controller (X5). */
    const Controller* getController() const { return &_controller; }

    /**
     * @brief Query the frame if data is available under "key"
     * @param key
     * @return true if frame contains this key
     */
    bool hasKey(const std::string& key) const;

    /**
     * @brief Retrieves data from frame
     * @param key
     * @return Data on success, empty if failed
     */
    boost::any getData(const std::string& key);

    /**
     * @brief Removes data from the Frame
     * @param key Data identifier
     */
    void removeData(const std::string& key);

    /**
     * @brief Do an iteration through all filters
     */
    void runOnce();

    /**
     * @brief Loop over all filters in a separate thread
     */
    void run();

    /**
     * @brief Stops in exist the execution filter thread
     */
    void stop();

    /**
     * @brief Adds external toffy filter at runtime
     * @param name Filter identifier
     * @param fn Pointer to the Filter creation function
     *
     */
    void loadFilter(std::string name, CreateFilterFn fn);

    void loadPlugin(std::string lib);

    /**
     * @brief Getter for the base FilterBank
     * @return Pointer to base Filterbank on success, NULL in failed
     *
     * A non-owning observer (P2-5): the Player's Controller owns the bank, so
     * this pointer is valid for as long as the Player is. The .get() is new
     * with P2-5 -- Controller::baseFilterBank is a FilterPtr now -- and is the
     * only change a caller of this function has to make.
     */
    FilterBank* filterBank() { return _controller.baseBank().get(); }

    Controller* getController() { return &_controller; }

   private:
    Controller _controller;

    void loadPlugins(const boost::property_tree::ptree& pt);
};
}  // namespace toffy
