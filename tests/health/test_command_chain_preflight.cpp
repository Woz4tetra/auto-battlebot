#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <memory>
#include <string>

#include "../rl_policy/bundle_writer.hpp"
#include "config/config.hpp"
#include "health/command_chain.hpp"
#include "navigation/config.hpp"
#include "rl_policy/policy_bundle.hpp"
#include "time/manual_clock.hpp"

namespace auto_battlebot {
namespace {

constexpr const char *kRefusal = "so it is not loaded: ";

class CommandChainPreflightTest : public ::testing::Test {
   protected:
    void SetUp() override {
        dir_ = rl_test::fresh_dir("chain_preflight_" + std::to_string(::getpid()));
        shipped_chain_ = *navigation_of(profile("shipped", ""))->profile_command_chain;
    }
    void TearDown() override { std::filesystem::remove_all(dir_); }

    std::filesystem::path profile(const std::string &name, const std::string &overrides) const {
        const auto path = dir_ / (name + ".toml");
        rl_test::write_text(path,
                            "extends = \"mr_stabs_mk2_fid_zed_box\"\n\n[navigation.policy]\n"
                            "bundle = \"" +
                                (dir_ / "bundle").string() + "\"\n\n" + overrides);
        return path;
    }

    std::shared_ptr<RlPolicyNavigationConfiguration> navigation_of(
        const std::filesystem::path &profile_path) const {
        const ClassConfiguration config = load_classes_from_config(profile_path);
        const auto *navigation =
            dynamic_cast<const RlPolicyNavigationConfiguration *>(config.navigation.get());
        if (navigation == nullptr) throw std::runtime_error("the profile runs no RL policy");
        return std::make_shared<RlPolicyNavigationConfiguration>(*navigation);
    }

    void export_bundle_for(const CommandChain &chain) const {
        const auto bundle = dir_ / "bundle";
        std::filesystem::remove_all(bundle);
        std::filesystem::copy(rl_test::constant_bundle(), bundle);
        std::string table = "\n[command_chain]\n";
        for (const auto &[key, value] : chain) table += key + " = \"" + value + "\"\n";
        rl_test::write_text(bundle / "manifest.toml",
                            rl_test::read_text(bundle / "manifest.toml") + table);
    }

    std::string refused_differences(const std::filesystem::path &profile_path) const {
        const auto navigation = navigation_of(profile_path);
        try {
            make_navigation(*navigation, std::make_shared<ManualClock>());
        } catch (const rl_policy::PolicyBundleError &e) {
            const std::string error = e.what();
            const size_t at = error.find(kRefusal);
            return at == std::string::npos ? error
                                           : error.substr(at + std::string(kRefusal).size());
        }
        return "";
    }

    std::filesystem::path dir_;
    CommandChain shipped_chain_;
};

TEST_F(CommandChainPreflightTest, BundleExportedForTheShippedProfileLoads) {
    export_bundle_for(shipped_chain_);
    EXPECT_EQ(refused_differences(profile("same", "")), "");
}

TEST_F(CommandChainPreflightTest, EveryOverriddenKeyIsNamedAndEqualKeysAreNot) {
    export_bundle_for(shipped_chain_);
    const auto changed = profile("changed",
                                 "[transmitter]\nmax_motor_rpm_per_s = 777\n"
                                 "drive_processor = \"TankDriveProcessor\"\n");
    EXPECT_EQ(refused_differences(changed),
              "drive_processor: bundle " + shipped_chain_.at("drive_processor") +
                  ", profile TankDriveProcessor; "
                  "max_motor_rpm_per_s: bundle " +
                  shipped_chain_.at("max_motor_rpm_per_s") + ", profile 777");
}

TEST_F(CommandChainPreflightTest, SwappingTheShippedTransmitterFileNamesTheLinkKeys) {
    export_bundle_for(shipped_chain_);
    const std::string differences = refused_differences(
        profile("opentx", "[transmitter]\nfrom = \"transmitters/mr_stabs_mk2_opentx\"\n"));
    EXPECT_NE(differences.find("transmitter: bundle EspNowTransmitter, profile OpenTxTransmitter"),
              std::string::npos)
        << differences;
    EXPECT_NE(differences.find("protocol_version: bundle " + shipped_chain_.at("protocol_version") +
                               ", profile none"),
              std::string::npos)
        << differences;
    EXPECT_EQ(differences.find("drive_processor"), std::string::npos) << differences;
}

TEST_F(CommandChainPreflightTest, KeysMissingFromEitherSideAreNamed) {
    CommandChain other_build = shipped_chain_;
    other_build.erase("protocol_version");
    other_build["drive_mode"] = "WHEELS";
    export_bundle_for(other_build);
    EXPECT_EQ(refused_differences(profile("same", "")),
              "drive_mode: bundle WHEELS, profile (missing); "
              "protocol_version: bundle (missing), profile " +
                  shipped_chain_.at("protocol_version"));
}

}  // namespace
}  // namespace auto_battlebot
