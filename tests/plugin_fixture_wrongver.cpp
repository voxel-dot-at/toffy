/*
 * A real plug-in, built as a MODULE, so that tests/test_plugin_loading.cpp can
 * dlopen() it and prove the loader actually loads.
 *
 * Until now the plug-in path was only ever exercised with a library that does not
 * exist, which tests the failure branch and nothing else -- including the part
 * that matters, that init() runs and what it registers becomes usable.
 */
#include <toffy/common/plugins.hpp>
#include <toffy/filter.hpp>
#include <toffy/filterfactory.hpp>
#include <toffy/common/plugin_abi.hpp>

namespace {
/// Minimal filter the plug-in registers, so the test can observe that init() ran
/// and that what it registered is reachable through the factory afterwards.
class PluginMarkerFilter : public toffy::Filter
{
   public:
    PluginMarkerFilter() : toffy::Filter("p210wrongver") {}
    bool filter(const toffy::Frame &, toffy::Frame &) override
    {
        return true;
    }
};
}  // namespace

extern "C" void init(toffy::FilterFactory *ff)
{
    ff->registerCreator("test.p210wrongver",
                        []() -> toffy::Filter * { return new PluginMarkerFilter(); });
}

// The current plug-in ABI: this fixture is the reference example of what a plug-in
// must export, so it declares the version rather than being exempt from the check.
// Reports a version this libtoffy does not implement: the fixture for a plug-in
// built against a FUTURE (or otherwise different) ABI. 999 so it cannot ever
// collide with a real one.
extern "C" int toffy_plugin_abi_version(void) { return 999; }
