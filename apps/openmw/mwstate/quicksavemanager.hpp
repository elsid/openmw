#ifndef GAME_STATE_QUICKSAVEMANAGER_H
#define GAME_STATE_QUICKSAVEMANAGER_H

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "character.hpp"

namespace MWState
{
    class QuickSaveManager
    {
        std::string mSaveName;
        unsigned int mMaxSaves;
        std::vector<const Slot*> mSlots;
        std::vector<std::filesystem::path> mPendingPaths;

    public:
        QuickSaveManager(std::string& saveName, unsigned int maxSaves);
        ///< A utility class to manage multiple quicksave slots
        ///
        /// \param saveName The name of the save ("QuickSave", "AutoSave", etc)
        /// \param maxSaves The maximum number of save slots to create before recycling old ones

        void visitSave(const Slot* saveSlot);
        ///< Visits the given \a slot \a

        // Visits a save that is still being written, so it is newer than every slot
        void visitPendingSave(std::string_view description, const std::filesystem::path& path);

        // Returns the file the next quicksave should replace: the oldest quicksave visited, or nothing if a new slot
        // can be made
        std::optional<std::filesystem::path> getNextQuickSavePath() const;
    };
}

#endif
