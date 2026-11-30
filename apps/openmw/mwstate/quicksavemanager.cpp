#include "quicksavemanager.hpp"

#include <algorithm>

MWState::QuickSaveManager::QuickSaveManager(std::string& saveName, unsigned int maxSaves)
    : mSaveName(saveName)
    , mMaxSaves(maxSaves)
{
}

void MWState::QuickSaveManager::visitSave(const Slot* saveSlot)
{
    if (mSaveName == saveSlot->mProfile.mDescription)
        mSlots.push_back(saveSlot);
}

void MWState::QuickSaveManager::visitPendingSave(std::string_view description, const std::filesystem::path& path)
{
    if (mSaveName == description && std::ranges::find(mPendingPaths, path) == mPendingPaths.end())
        mPendingPaths.push_back(path);
}

std::optional<std::filesystem::path> MWState::QuickSaveManager::getNextQuickSavePath() const
{
    std::size_t savesCount = mPendingPaths.size();
    const Slot* oldestSlot = nullptr;
    for (const Slot* slot : mSlots)
    {
        // A slot being overwritten is as new as the pending save
        if (std::ranges::find(mPendingPaths, slot->mPath) != mPendingPaths.end())
            continue;
        ++savesCount;
        if (oldestSlot == nullptr || slot->mTimeStamp <= oldestSlot->mTimeStamp)
            oldestSlot = slot;
    }

    if (savesCount < mMaxSaves)
        return std::nullopt;

    if (oldestSlot != nullptr)
        return oldestSlot->mPath;

    return mPendingPaths.front();
}
