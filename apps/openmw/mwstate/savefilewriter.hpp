#ifndef OPENMW_APPS_OPENMW_MWSTATE_SAVEFILEWRITER_H
#define OPENMW_APPS_OPENMW_MWSTATE_SAVEFILEWRITER_H

#include <components/esm3/globalmap.hpp>
#include <components/esm3/savedgame.hpp>
#include <components/sceneutil/workqueue.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

namespace SceneUtil
{
    class ImageEncoder;
}

namespace MWState
{
    struct SaveFile
    {
        std::filesystem::path mPath;
        // The whole save but the saved game header and the global map records
        std::string mRecords;
        std::size_t mProfileOffset = 0;
        // Without the screenshot
        ESM::SavedGame mProfile;
        std::shared_ptr<SceneUtil::ImageEncoder> mScreenshot;
        std::size_t mGlobalMapOffset = 0;
        // Without the image
        ESM::GlobalMap mGlobalMap;
        std::shared_ptr<SceneUtil::ImageEncoder> mGlobalMapImage;
        std::chrono::steady_clock::time_point mRequestTime;
    };

    // Runs in a work queue thread, so it must not use MWBase::Environment. Depends on the image encoders.
    class SaveFileWriter final : public SceneUtil::WorkItem
    {
    public:
        explicit SaveFileWriter(SaveFile&& file);

        void doWork() override;

        const std::optional<std::string>& getError() const { return mError; }

        // The saved game header with the screenshot
        const ESM::SavedGame& getProfile() const { return mProfile; }

        void cancel() { mCancelled = true; }

    private:
        SaveFile mFile;
        ESM::SavedGame mProfile;
        std::optional<std::string> mError;
        std::atomic_bool mCancelled{ false };
    };
}

#endif
