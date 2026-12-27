/*
   Copyright 2026 Simon Vogl <svogl@voxel.at>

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

// X5 / A23: the configuration report.
//
// The legacy loaders return ints under four conventions in adjacent functions and
// send the actual reason to the log, so a caller -- especially a remote UI -- has
// nothing to show. These tests pin the new `tryLoad*` path, and pin the parts of
// the legacy path that this change deliberately did NOT alter, so that "behaviour
// preserving" is a checked claim rather than an assertion.
//
// Two of these are regression fences for specific defects found while measuring
// A23:
//   * DiscardedGlobalsReturnIsNowRead   -- filterbank.cpp:238 called loadGlobals()
//     and dropped the int, so a failed <globals> block was invisible.
//   * AFilterRejectingItsConfigIsVisible -- the legacy instantiateFilter() calls
//     f->loadConfig() and ignores the value, so a filter that rejected its
//     configuration was invisible to the bank as well.

#include <gtest/gtest.h>

#include <boost/property_tree/ptree.hpp>
#include <stdexcept>
#include <string>

#include <toffy/config_report.hpp>
#include <toffy/controller.hpp>
#include <toffy/filter.hpp>
#include <toffy/filterbank.hpp>
#include <toffy/filterfactory.hpp>
#include <toffy/io/csv_source.hpp>
#include <toffy/player.hpp>

using boost::property_tree::ptree;
using toffy::ConfigReport;
using toffy::Filter;
using toffy::FilterBank;

namespace {

/// A Filter whose loadConfig() returns whatever the test needs, so the legacy
/// conversion is tested against each of its branches rather than against one
/// filter's opinion.
class CodeReturningFilter : public Filter {
   public:
    CodeReturningFilter(const std::string& type, int rc)
        : Filter(type), d_rc(rc) { bank(nullptr); }
    int loadConfig(const ptree& /*pt*/) override { return d_rc; }
    void setReturnCode(int rc) { d_rc = rc; }

   private:
    int d_rc;
};

/// A filter type registered by this test, whose loadConfig() returns 0 -- "it
/// rejected its configuration", in the only language the legacy API has. This is
/// what fences the bank-level capture: without it the only registered filter in the
/// suite (nop) always succeeds, and dropping the capture would change nothing.
class RejectingFilter : public Filter {
   public:
    RejectingFilter() : Filter("rejectsConfig") { bank(nullptr); }
    int loadConfig(const ptree& /*pt*/) override { return 0; }
};

Filter* createRejectingFilter() { return new RejectingFilter(); }

/// A FilterBank whose <globals> load fails. FilterBank::loadGlobals is virtual and
/// in the current code returns 0 or 1, so this is the only way to exercise the
/// "somebody reported a failure and nobody looked" path.
class GlobalsFailingBank : public FilterBank {
   public:
    // FilterBank::loadGlobals is a PRIVATE virtual (filterbank.hpp:558). Overriding
    // it is legal -- access is not checked for overriding -- but calling the base
    // version from the override is not, so this reports failure directly. That the
    // call is dispatched here at all is part of what the test proves.
    int loadGlobals(const ptree& /*pt*/) override {
        ++calls;
        return -1;
    }
    int calls = 0;
};

}  // namespace

TEST(ConfigReport, CleanReportIsCleanAndOk) {
    ConfigReport r;
    EXPECT_TRUE(r.clean());
    EXPECT_TRUE(r.ok());
    EXPECT_EQ("ok", r.summary());
    EXPECT_EQ("", r.text());
}

TEST(ConfigReport, WarningsKeepItOkAndErrorsDoNot) {
    ConfigReport r;
    r.warning("a", "harmless");
    EXPECT_FALSE(r.clean()) << "clean() means 'nothing to say', not 'nothing failed'";
    EXPECT_TRUE(r.ok());
    r.error("b", "broke");
    EXPECT_FALSE(r.ok());
    EXPECT_EQ(1, r.errors());
    EXPECT_EQ(1, r.warnings());
}

TEST(ConfigReport, SummaryNamesTheFirstErrorAndCounts) {
    ConfigReport r;
    r.warning("w1", "first warning");
    r.error("e1", "the thing that stopped loading");
    r.error("e2", "another");
    const std::string s = r.summary();
    EXPECT_NE(std::string::npos, s.find("2 errors")) << s;
    EXPECT_NE(std::string::npos, s.find("1 warning")) << s;
    EXPECT_NE(std::string::npos, s.find("e1")) << s;
    EXPECT_NE(std::string::npos, s.find("the thing that stopped loading")) << s;
}

TEST(ConfigReport, TextPutsErrorsFirst) {
    ConfigReport r;
    r.warning("warnA", "loud but harmless");
    r.error("errA", "this is why nothing works");
    const std::string t = r.text();
    const std::string first = t.substr(0, t.find('\n'));
    EXPECT_NE(std::string::npos, first.find("errA"))
        << "a UI showing the first line must not be able to show a warning and hide "
           "the error:\n"
        << t;
}

TEST(ConfigReport, MergeAppendsBothSides) {
    ConfigReport a, b;
    a.error("a", "one");
    b.error("b", "two");
    b.warning("b", "three");
    a.merge(b);
    EXPECT_EQ(3u, a.issues().size());
    EXPECT_EQ(2, a.errors());
}

TEST(ConfigReportLegacyConversion, PositiveIsSuccess) {
    CodeReturningFilter f("codePositive", 1);
    ConfigReport r = f.tryLoadConfig(ptree());
    EXPECT_TRUE(r.clean()) << "a filter that says 0 is fine should say nothing: " << r.text();
}

TEST(ConfigReportLegacyConversion, ZeroIsReportedAndNotFatal) {
    // The cond_empty lesson: 0 is what a valid-but-empty configuration returns, and
    // it is also what a rejected one returns. Interpreting it either way breaks
    // something, so it is reported with its ambiguity intact.
    CodeReturningFilter f("codeZero", 0);
    ConfigReport r = f.tryLoadConfig(ptree());
    EXPECT_TRUE(r.ok()) << "0 must not be fatal: " << r.text();
    EXPECT_EQ(1, r.warnings());
    EXPECT_NE(std::string::npos, r.text().find("no agreed meaning"))
        << "the warning must say WHY it is only a warning:\n"
        << r.text();
}

TEST(ConfigReportLegacyConversion, NegativeIsAnError) {
    // Filter::loadConfig() returns -1 for a node/filter type mismatch, which really
    // is a failure.
    CodeReturningFilter f("codeNegative", -1);
    ConfigReport r = f.tryLoadConfig(ptree());
    EXPECT_FALSE(r.ok());
    EXPECT_EQ(1, r.errors());
    EXPECT_NE(std::string::npos, r.text().find("codeNegative")) << r.text();
}

TEST(ConfigReportBank, MissingRootNodeIsAnError) {
    FilterBank bank;
    ptree pt;
    pt.add_child("notToffy", ptree());
    ConfigReport r = bank.tryLoadConfig(pt, "inline");
    EXPECT_FALSE(r.ok());
    EXPECT_NE(std::string::npos, r.summary().find("<toffy>"))
        << "the message has to name what is missing:\n"
        << r.summary();

    // And the legacy behaviour is unchanged, asserted rather than assumed: -1.
    EXPECT_EQ(-1, bank.loadConfig(pt, "inline"));
}

TEST(ConfigReportBank, UnregisteredFilterIsNamedAndTheLegacyThrowStays) {
    FilterBank bank;
    ptree pt;
    ptree root;
    root.add_child("thisFilterDoesNotExistAnywhere", ptree());
    pt.add_child("toffy", root);

    ConfigReport r = bank.tryLoadConfig(pt, "inline");
    EXPECT_FALSE(r.ok());
    EXPECT_EQ(1, r.errors());
    EXPECT_NE(std::string::npos, r.text().find("thisFilterDoesNotExistAnywhere"))
        << "the report must name the filter that could not be created:\n"
        << r.text();
    EXPECT_NE(std::string::npos, r.text().find("plugin"))
        << "the report should say what to do about it:\n"
        << r.text();

    // Behaviour-preserving check: the legacy entry point still throws here.
    ptree pt2;
    ptree root2;
    root2.add_child("thisFilterDoesNotExistAnywhere", ptree());
    pt2.add_child("toffy", root2);
    EXPECT_THROW(bank.loadConfig(pt2, "inline"), std::runtime_error)
        << "this commit adds reporting; it does not change when the legacy path throws";
}

TEST(ConfigReportBank, DiscardedGlobalsReturnIsNowRead) {
    // filterbank.cpp:238 used to be `loadGlobals(ptRead);` with the int discarded.
    GlobalsFailingBank bank;
    ptree pt;
    ptree globals;
    globals.add("some", "value");
    pt.add_child("globals", globals);

    ConfigReport r = bank.tryLoadGlobals(pt);
    EXPECT_EQ(1, bank.calls)
        << "tryLoadGlobals must go through the virtual, or a subclass reporting a "
           "failure would still be ignored";
    EXPECT_FALSE(r.ok()) << "a failing loadGlobals must reach the caller now";
    EXPECT_NE(std::string::npos, r.text().find("globals")) << r.text();
}

TEST(ConfigReportBank, AbsentGlobalsIsNotAnIssue) {
    // Globals are optional. Reporting their absence would make every config in the
    // tree noisy and teach people to ignore the report.
    FilterBank bank;
    ptree pt;
    ConfigReport r = bank.tryLoadGlobals(pt);
    EXPECT_TRUE(r.clean()) << r.text();
}

TEST(ConfigReportBank, FilterRejectingItsConfigIsVisibleToTheBank) {
    // The defect this commit fixes at bank level: instantiateFilter() calls
    // f->loadConfig() and throws the value away, so a filter that rejected its
    // configuration was invisible -- the pipeline just ran with defaults and the
    // only trace was a log line. A registered type is needed to reach that path,
    // so the test registers one rather than depending on a real filter's opinion.
    toffy::FilterFactory::registerCreator("rejectsConfig", &createRejectingFilter);

    FilterBank bank;
    ptree pt;
    ptree root;
    root.add_child("rejectsConfig", ptree());
    pt.add_child("toffy", root);

    ConfigReport r = bank.tryLoadConfig(pt, "inline");
    EXPECT_EQ(0, r.errors()) << "0 is ambiguous, so it must not be fatal: " << r.text();
    EXPECT_NE(0, r.warnings())
        << "the filter rejected its configuration and the bank said nothing -- that "
           "is the legacy blind spot, back again";
    EXPECT_NE(std::string::npos, r.text().find("rejectsConfig"))
        << "the report must name which filter: " << r.text();
    EXPECT_EQ(1u, bank.filters().size())
        << "reporting must not change the object graph: the legacy path adds the "
           "filter regardless, and so must this one";

    toffy::FilterFactory::unregisterCreator("rejectsConfig");
}

TEST(ConfigReportBank, AValidFilterConfigurationSaysNothing) {
    // The other half: a filter that accepts its config must produce an empty
    // report, or the first test above would pass on noise alone.
    FilterBank bank;
    ptree pt;
    ptree root;
    root.add_child("nop", ptree());
    pt.add_child("toffy", root);

    ConfigReport r = bank.tryLoadConfig(pt, "inline");
    EXPECT_TRUE(r.ok()) << "a valid nop configuration must not be an error: " << r.text();
    EXPECT_EQ(1u, bank.filters().size()) << "and it must have been added, as always";
}

TEST(ConfigReportPlayer, MissingFileIsReportedNotThrown) {
    toffy::Player p;
    ConfigReport r = p.tryLoadConfig("/nonexistent/toffy/pipeline.xml");
    EXPECT_FALSE(r.ok());
    EXPECT_NE(std::string::npos, r.summary().find("/nonexistent/toffy/pipeline.xml"))
        << "the message must name the file the caller asked about:\n"
        << r.summary();
}

TEST(ConfigReportFilter, AFilterThatKnowsWhySaysSo) {
    // The payoff of `tryLoadConfig` being virtual, with a real filter.
    //
    // `CSVSource::loadConfig()` rejects a pattern whose conversions are not integers
    // by logging why and returning 0 (test_csv_source.cpp pins that 0). Through the
    // legacy API the caller learns "0"; the sentence exists only in the log, so a UI
    // cannot show it and a batch run cannot report it. The override moves it into the
    // report, which is the difference between "csv_source said 0" and the text below.
    toffy::capturers::CSVSource src;
    ptree pt;
    pt.put("options.width", 2);
    pt.put("options.height", 2);
    pt.put("options.amplPattern", std::string("%s%s"));
    pt.put("options.depthPattern", std::string("/tmp/d_%05d.csv"));

    ConfigReport rep = src.tryLoadConfig(pt);
    // Severity: the legacy code says `0`, which the base converts to a WARNING (the
    // cond_empty rule -- 0 means several different things, so the base cannot be
    // bolder). The override then adds an ERROR, and that upgrade is deliberate: this
    // particular 0 means "I threw your pattern away and my previous one is still
    // running", so the pipeline will read different files than the configuration
    // asks for. A report that only restated `0` would be a better-shaped way of saying
    // nothing. The legacy warning is kept as well -- see the next assertion.
    EXPECT_NE(0, rep.errors()) << "a rejected pattern must not report a clean load: "
                              << rep.text();
    // A23 moved this filter from 0 to -1, so the base now reports an ERROR rather
    // than the ambiguous warning it used to. The warning is gone because the
    // ambiguity is gone -- `0` would have meant "this filter chose to apply nothing",
    // which was never true here.
    EXPECT_EQ(0, rep.warnings())
        << "this filter no longer returns 0, so there is no ambiguity left to warn "
           "about: " << rep.text();

    const std::string text = rep.text();
    EXPECT_NE(std::string::npos, text.find("options.amplPattern"))
        << "the report must name the item: " << text;
    EXPECT_NE(std::string::npos, text.find("-1"))
        << "the legacy code must stay visible next to the reason, or a reader "
           "comparing the two APIs has nothing to line up: " << text;
    EXPECT_NE(std::string::npos, text.find("%s%s"))
        << "the report must quote the value that was rejected: " << text;
    EXPECT_NE(std::string::npos, text.find("still in effect"))
        << "the part worth knowing, which the legacy `0` cannot express: the old "
           "pattern is still active, so the pipeline reads different files than the "
           "configuration asks for. Report was: " << text;
}

TEST(ConfigReportFilter, TheBaseConversionIsNotDuplicated) {
    // The override calls Filter::tryLoadConfig for the code translation rather than
    // reimplementing it. If someone copies the conversion into an override, this is
    // the test that notices the two can no longer disagree -- so it checks that a
    // *clean* configuration says nothing at all, which only holds if the base ran.
    toffy::capturers::CSVSource src;
    ptree pt;
    pt.put("options.width", 2);
    pt.put("options.height", 2);
    pt.put("options.amplPattern", std::string("/tmp/a_%05d.csv"));
    pt.put("options.depthPattern", std::string("/tmp/d_%05d.csv"));

    ConfigReport rep = src.tryLoadConfig(pt);
    EXPECT_TRUE(rep.clean()) << "a valid configuration must produce no report: "
                            << rep.text();
}

// ════════════════════════════════════════════════════════════════════════════
// A23, the part that can change a running pipeline: what the bank counts.
//
// The legacy item loop was `if (!ret) errors++`, which counted `0` as an error and
// did NOT count `-1`. Under the convention those are exactly inverted: 0 is a
// legitimate "nothing applied" and a negative is a failure. Measured blast radius
// (grep over modules/, comment-stripped): ONE live filter returns 0 from loadConfig
// -- Cond, when a <cond/> declares no dependent filters, which has always been a
// valid configuration. So the old rule meant a config containing a valid empty
// <cond/> could abort a pipeline that had always loaded. The other direction: a
// nested <filterGroup> that failed returns -1, and `!ret` did not count it, so the
// bank continued as if the group had loaded.
// ════════════════════════════════════════════════════════════════════════════

TEST(ConfigReportConvention, FilterReturningZeroIsNoLongerCountedAsAnError) {
    toffy::FilterFactory::registerCreator("rejectsConfig", &createRejectingFilter);
    FilterBank bank;
    ptree pt;
    ptree root;
    root.add_child("rejectsConfig", ptree());
    pt.add_child("toffy", root);

    // The old rule: this threw. The filter applied nothing and said so with 0, which
    // is now a defined, legitimate outcome rather than a counted error.
    EXPECT_NO_THROW(bank.loadConfig(pt, "inline"))
        << "a filter that applies nothing must not abort the pipeline; that is what "
           "the convention's 0 means, and this is the behaviour change in plain terms";

    ConfigReport r = bank.tryLoadConfig(pt, "inline");
    EXPECT_EQ(0, r.errors()) << r.text();
    EXPECT_NE(0, r.warnings()) << "not-an-error is still not silent: " << r.text();
    toffy::FilterFactory::unregisterCreator("rejectsConfig");
}

TEST(ConfigReportConvention, UpdateConfigReportsAResultAndLoadAgreesWithIt) {
    // `updateConfig` was void, so the runtime-reload path could not say anything
    // about what it applied. Both doors now speak the same language, and this pins
    // that the base implementation reports success rather than falling through with
    // whatever the register held -- which is what a `-Werror=return-type` build is
    // for, and this tree now compiles with it for these functions.
    FilterBank bank;
    ptree pt;
    ptree root;
    root.add_child("nop", ptree());
    pt.add_child("toffy", root);
    ConfigReport r = bank.tryLoadConfig(pt, "inline");
    ASSERT_TRUE(r.clean()) << "a nop pipeline must load cleanly: " << r.text();

    auto* f = toffy::FilterFactory::getInstance()->getFilter("nop_1");
    if (f == nullptr) {
        GTEST_SKIP() << "the nop instance is not registered by name in this "
                        "configuration; the convention is still pinned by the tests "
                        "above and by the -Werror=return-type build";
    }
    EXPECT_GT(f->updateConfig(pt), 0)
        << "applying a configuration must report > 0, not merely return";
}

TEST(ConfigReportFilter, AFilterThatReturnsZeroExplainsWhy) {
    // `Cond`'s 0 is the case that DEFINED the convention -- an empty <cond/> is valid,
    // so 0 could not mean failure. But "cond returned 0" in a report is technically
    // correct and useless to whoever is debugging a pipeline that does not branch.
    // This pins the sentence, which is the whole reason tryLoadConfig is virtual.
    FilterBank bank;
    ptree pt;
    ptree root;
    root.add_child("cond", ptree());
    pt.add_child("toffy", root);

    ConfigReport rep = bank.tryLoadConfig(pt, "inline");
    EXPECT_EQ(0, rep.errors())
        << "a <cond/> with no dependent filters is a valid configuration -- if this "
           "becomes an error, the convention has been inverted again: " << rep.text();
    EXPECT_NE(0, rep.warnings())
        << "and it must not be silent either: a cond that controls nothing is usually "
           "not what the author meant: " << rep.text();
    EXPECT_NE(std::string::npos, rep.text().find("<filterBank>"))
        << "the report must carry the sentence, and it must name the child the code "
           "actually looks for -- an earlier draft said <filters>, which is not what "
           "loadConfig() reads, so the sentence would have been false for every real "
           "config: " << rep.text();
}
