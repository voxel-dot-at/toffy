/*
 * toffy cleanup -- P2-10, the three plugin loaders.
 *
 * The same feature was implemented three times, with three different failure
 * modes:
 *
 *   Player::loadPlugins      looks up "toffy.plugins", catches, logs a warning
 *   Controller::loadPlugins  looks up "toffy.plugins", THROWS ptree_bad_path
 *   FilterBank::loadPlugins  looks up "plugins"           THROWS, and discards
 *                                                          the dlopen handle
 *
 * The throw matters because a config with no <plugins> node is normal:
 * a deployed wbox.xml has none at all (testbox.xml has an empty
 * one). Only Player::loadConfig() is on the live path, and it is the one that
 * catches -- which is why production works and why the other two have never
 * shown up as a failure. They are still public API, and still wrong.
 *
 * Copyright 2026 Simon Vogl <svogl@voxel.at>
 * Licensed under the Apache License, Version 2.0.
 */

#include <string>

#include <gtest/gtest.h>

#include <boost/property_tree/ptree.hpp>
#include <log4cplus/callbackappender.h>
#include <log4cplus/logger.h>

#include <toffy/controller.hpp>
#include <toffy/filterbank.hpp>
#include <toffy/common/plugin_abi.hpp>

using boost::property_tree::ptree;

namespace {

void capture_to_string(void* cookie, log4cplus_char_t const* message,
                       log4cplus_char_t const* /*loggerName*/,
                       log4cplus_loglevel_t /*ll*/, log4cplus_char_t const* /*thread*/,
                       log4cplus_char_t const* /*thread2*/,
                       unsigned long long /*timestamp_secs*/,
                       unsigned long /*timestamp_usecs*/,
                       log4cplus_char_t const* /*file*/,
                       log4cplus_char_t const* /*function*/, int /*line*/)
{
    static_cast<std::string*>(cookie)->append(message).push_back('\n');
}

/// Captures log records into a string and removes only its own appender again.
/// Same shape as tests/test_logging.cpp; duplicated rather than shared because
/// test targets are deliberately independent.
class Capture
{
   public:
    Capture()
    {
        appender = log4cplus::SharedAppenderPtr(
            new log4cplus::CallbackAppender(&capture_to_string, &text_));
        log4cplus::Logger::getRoot().addAppender(appender);
    }
    ~Capture() { log4cplus::Logger::getRoot().removeAppender(appender); }
    std::string text() const { return text_; }

   private:
    std::string text_;
    log4cplus::SharedAppenderPtr appender;
};

/// A config with a <plugins> node naming a library that does not exist. The
/// point is not to load anything: it is to have something in the node that the
/// loader will visibly try, so "did it even find the node" becomes observable.
ptree configWithOnePlugin(const std::string& lib)
{
    ptree pt;
    ptree plugins;
    plugins.add("plugin", lib);
    pt.add_child("toffy.plugins", plugins);
    return pt;
}

/// A config with no <plugins> node at all -- the shape of wbox.xml.
ptree configWithoutPlugins()
{
    ptree pt;
    pt.put("toffy.globals.options.something", "1");
    return pt;
}

const std::string kBogus = "toffy-p210-definitely-not-a-real-plugin.so";

/// FilterBank::loadPlugins is protected, so a test needs a subclass to reach it.
/// Worth noting: protected-and-never-called is a different thing from public API.
/// Nothing in toffy or either consumer subclasses FilterBank except Cond and
/// ParallelFilter, and neither calls this, so consolidating it is not the API
/// break the plan assumed it would have to be.
class ExposedFilterBank : public toffy::FilterBank
{
   public:
    using toffy::FilterBank::loadPlugins;
};

}  // namespace

// ---------------------------------------------------------------------------

TEST(PluginLoadingP210, MissingPluginsNodeDoesNotThrowViaController)
{
    toffy::Controller c;
    // ptree::get_child() throws ptree_bad_path on a missing path. A config that
    // simply has no plugins is not an error, and boxes' wbox.xml is one.
    EXPECT_NO_THROW(c.loadPlugins(configWithoutPlugins()));
}

TEST(PluginLoadingP210, MissingPluginsNodeDoesNotThrowViaFilterBank)
{
    ExposedFilterBank fb;
    EXPECT_NO_THROW(fb.loadPlugins(configWithoutPlugins()));
}

TEST(PluginLoadingP210, FilterBankFindsTheSameNodeTheOthersDo)
{
    // The node-name split was the silent half of the bug: FilterBank looked up
    // "plugins" while every config in the tree nests it as /toffy/plugins, so it
    // could never find what the other two found. This asserts the loop actually
    // ran over the entry, by observing that it tried to dlopen it.
    ExposedFilterBank fb;
    Capture cap;
    fb.loadPlugins(configWithOnePlugin(kBogus));

    EXPECT_NE(std::string::npos, cap.text().find(kBogus))
        << "FilterBank::loadPlugins did not visit the <plugins> node that "
           "Player and Controller find; it is still looking for a differently "
           "named node";
}

TEST(PluginLoadingP210, UnloadableLibraryIsAWarningAndNotACrash)
{
    toffy::Controller c;
    Capture cap;
    EXPECT_NO_THROW(c.loadPlugins(configWithOnePlugin(kBogus)));
    EXPECT_NE(std::string::npos, cap.text().find(kBogus))
        << "a plugin that cannot be loaded should at least be named in the log";
}

TEST(PluginLoadingP210, EmptyPluginsNodeIsFineEverywhere)
{
    // testbox.xml's shape: <plugins></plugins>. Present but empty.
    ptree pt;
    pt.add_child("toffy.plugins", ptree());

    toffy::Controller c;
    ExposedFilterBank fb;
    EXPECT_NO_THROW(c.loadPlugins(pt));
    EXPECT_NO_THROW(fb.loadPlugins(pt));
}

TEST(PluginLoadingP210, ARealPluginLoadsAndWhatItRegistersIsUsable)
{
    // The end-to-end case. Everything above this exercises the failure branch;
    // this is the only test in the tree that dlopens a plug-in that exists and
    // checks that init() actually ran and that what it registered is reachable.
    toffy::FilterFactory::getInstance();  // warm, so hasCreator() means what it says
    ASSERT_FALSE(toffy::FilterFactory::hasCreator("test.p210plugin"))
        << "the fixture registered itself without being loaded";

    const size_t before = toffy::commons::plugins::loadedHandles().size();

    toffy::Controller c;
    c.loadPlugins(configWithOnePlugin(TOFFY_TEST_PLUGIN));

    EXPECT_TRUE(toffy::FilterFactory::hasCreator("test.p210plugin"))
        << "the plug-in was not loaded, or init() was not called";

    // Single owner: the handle is recorded, not discarded. This is the specific
    // thing FilterBank::loadPlugins used to get wrong.
    EXPECT_EQ(before + 1, toffy::commons::plugins::loadedHandles().size())
        << "a successfully loaded plug-in handle was not recorded by the loader";
}

TEST(PluginLoadingP210, FilterBankPathRecordsTheHandleToo)
{
    // The same fixture through the FilterBank entry point, which is the one that
    // used to throw its handles away. If this regresses, the leak comes back for
    // that caller only -- which is exactly the kind of divergence three copies
    // produced.
    toffy::FilterFactory::getInstance();
    const size_t before = toffy::commons::plugins::loadedHandles().size();

    ExposedFilterBank fb;
    fb.loadPlugins(configWithOnePlugin(TOFFY_TEST_PLUGIN));

    EXPECT_EQ(before + 1, toffy::commons::plugins::loadedHandles().size());
}

// ════════════════════════════════════════════════════════════════════════════
// The plug-in ABI gate.
//
// Why these exist: `loadOne()` used to ask a library for exactly one symbol,
// `init`, and then call it. A plug-in built against a different toffy answers that
// question correctly and is still a memory-corruption hazard, because nothing about
// the disagreement shows up as a symbol the loader can miss -- a virtual call's
// mangled name does not encode the vtable layout, and `RTLD_LAZY` defers even
// genuinely undefined symbols until the first call. So the previous tests in this
// file ("a missing library is handled") could all stay green while a real plug-in
// walked on a vtable the two sides read differently.
//
// A plug-in must now declare `toffy_plugin_abi_version`, and the three cases below
// are the whole interesting state space: declares the right one, declares a wrong
// one, declares nothing (which is every plug-in built before the check existed).
// The observable that matters is not the log line, it is that the refused library's
// filters never reach the factory.
// ════════════════════════════════════════════════════════════════════════════

namespace {

/// Whether a *creator* is registered -- not `findFilter()`, which asks whether a
/// live instance exists. A refused plug-in never gets to call registerCreator(), so
/// this is the query that shows the gate holding.
bool creatorRegistered(const std::string& type)
{
    return toffy::FilterFactory::hasCreator(type);
}

}  // namespace

TEST(PluginAbiGate, APlugInDeclaringTheCurrentAbiIsAccepted) {
    // The positive control for the gate: without it, the two refusals below could
    // pass because the loader rejects everything.
    // No "not registered before" precondition: an earlier test in this binary loads
    // the same fixture, and that is fine. What has to be true is that THIS load was
    // not refused, which the log assertion at the end checks.
    Capture cap;
    ExposedFilterBank fb;
    EXPECT_NO_THROW(fb.loadPlugins(configWithOnePlugin(TOFFY_TEST_PLUGIN)));
    EXPECT_TRUE(creatorRegistered("test.p210plugin"))
        << "a plug-in declaring the ABI this library implements must still load -- "
           "a gate that refuses everything is indistinguishable from a working one";
    EXPECT_EQ(std::string::npos, cap.text().find("Refusing"))
        << "the positive control. Without it the two refusals below could pass because "
           "the loader rejects every library: " << cap.text();
}

TEST(PluginAbiGate, APlugInThatCannotStateItsAbiIsRefusedAndNotRegistered) {
    // What every plug-in built before this check looks like. Refusing it is a
    // behaviour change for anyone deploying one: its filters disappear with an error
    // naming the file, instead of being registered and corrupting at the first
    // virtual call. Rebuilding against this toffy is the fix, and the message says so.
    EXPECT_FALSE(creatorRegistered("test.p210stale"));
    Capture cap;
    ExposedFilterBank fb;
    EXPECT_NO_THROW(fb.loadPlugins(configWithOnePlugin(TOFFY_TEST_PLUGIN_STALE)));

    EXPECT_FALSE(creatorRegistered("test.p210stale"))
        << "the gate's whole promise: nothing from a refused library reaches the "
           "factory, because a registered filter from a mismatched vtable is a crash "
           "with a config file attached";
    const std::string text = cap.text();
    EXPECT_NE(std::string::npos, text.find(TOFFY_TEST_PLUGIN_STALE))
        << "the message must name the file: " << text;
    EXPECT_NE(std::string::npos, text.find(TOFFY_PLUGIN_ABI_SYMBOL))
        << "the message must name the symbol that is missing, or the reader has no "
           "way to tell 'stale plug-in' from 'not a plug-in': " << text;
}

TEST(PluginAbiGate, APlugInDeclaringADifferentAbiIsRefusedAndNamedByNumber) {
    EXPECT_FALSE(creatorRegistered("test.p210wrongver"));
    Capture cap;
    ExposedFilterBank fb;
    EXPECT_NO_THROW(fb.loadPlugins(configWithOnePlugin(TOFFY_TEST_PLUGIN_WRONGVER)));

    EXPECT_FALSE(creatorRegistered("test.p210wrongver"))
        << "a declared-but-different ABI is the same hazard as an undeclared one";
    const std::string text = cap.text();
    EXPECT_NE(std::string::npos, text.find("999"))
        << "the report must carry the number the plug-in asked for, and this "
           "library's number, or the mismatch cannot be diagnosed from the log: "
        << text;
}
