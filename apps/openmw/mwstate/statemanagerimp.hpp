#ifndef GAME_STATE_STATEMANAGER_H
#define GAME_STATE_STATEMANAGER_H

#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "../mwbase/statemanager.hpp"

#include "charactermanager.hpp"

namespace Misc
{
    struct Image;
}

namespace SceneUtil
{
    class WorkQueue;
}

namespace MWState
{
    class SaveFileWriter;

    class StateManager : public MWBase::StateManager
    {
    private:
        struct NewGameRequest
        {
            bool mBypass;
        };

        struct PendingSave
        {
            std::filesystem::path mPath;
            std::string mDescription;
            std::shared_ptr<SaveFileWriter> mWriter;
        };

        // The first failure of those not shown yet and their count
        struct SaveFailures
        {
            std::string mDescription;
            std::string mError;
            std::size_t mCount = 0;
        };

        bool mQuitRequest;
        bool mAskLoadRecent;
        std::optional<NewGameRequest> mNewGameRequest;
        std::optional<std::pair<const Character*, std::filesystem::path>> mLoadRequest;
        State mState;
        CharacterManager mCharacterManager;
        double mTimePlayed;
        std::filesystem::path mLastSavegame;
        std::deque<PendingSave> mPendingSaves;
        std::shared_ptr<SceneUtil::WorkQueue> mWorkQueue;
        // The saves are written in the order they were made, so it is done when all of them are written
        std::shared_ptr<SaveFileWriter> mLastSaveWriter;
        // Shown in a dialog once no other dialog waits for an answer
        std::optional<SaveFailures> mSaveFailures;
        bool mInteractiveMessageBoxWasActive = false;

        void cleanup(bool force = false);

        // Lists the written saves and reports the failed ones
        void finishPendingSaves();

        // Listing a save changes the slots, and the save dialog keeps pointers to them
        bool canListSaves() const;

        void addSaveFailure(std::string_view description, std::string_view error);

        void showSaveFailures();

        // Removes the directory of a character that has neither a slot nor a pending save, as one left by a failed
        // first save
        void removeEmptyCharacterDirectory(const std::filesystem::path& directory);

        // Writes a new slot if there is no path
        void saveGameToPath(std::string_view description, std::optional<std::filesystem::path> path, SaveMode mode);

        void printSavegameFormatError(const std::string& exceptionText, const std::string& messageBoxText);

        bool confirmLoading(const std::vector<std::string_view>& missingFiles) const;

        Misc::Image makeScreenshot() const;

        std::map<int, int> buildContentFileIndexMap(const ESM::ESMReader& reader) const;

    public:
        StateManager(const std::filesystem::path& saves, const std::vector<std::string>& contentFiles,
            std::shared_ptr<SceneUtil::WorkQueue> workQueue);

        ~StateManager() override;

        void requestQuit() override;

        bool hasQuitRequest() const override;

        void askLoadRecent() override;

        void requestNewGame(bool bypass) override { mNewGameRequest = NewGameRequest{ .mBypass = bypass }; }

        void requestLoad(const Character* character, const std::filesystem::path& filepath) override
        {
            mLoadRequest.emplace(character, filepath);
        }

        State getState() const override;

        void newGame(bool bypass = false) override;
        ///< Start a new game.
        ///
        /// \param bypass Skip new game mechanics.

        void endGame();

        void resumeGame() override;

        void deleteGame(const MWState::Character* character, const MWState::Slot* slot) override;
        ///< Delete a saved game slot from this character. If all save slots are deleted, the character will be deleted
        ///< too.

        void saveGame(std::string_view description, const Slot* slot, SaveMode mode) override;
        ///< Write a saved game to \a slot or create a new slot if \a slot == 0.
        ///
        /// \note Slot must belong to the current character.

        /// Saves a file, using supplied filename, overwritting if needed
        /** This is mostly used for quicksaving and autosaving, for they use the same name over and over again
            \param name Name of save, defaults to "Quicksave"**/
        void quickSave(std::string name = "Quicksave") override;

        /// Loads the last saved file
        /** Used for quickload **/
        void quickLoad() override;

        // A work item waiting for the main thread would make it never return
        void waitForPendingSaves() override;

        void loadGame(const std::filesystem::path& filepath) override;
        ///< Load a saved game directly from the given file path. This will search the CharacterManager
        /// for a Character containing this save file, and set this Character current if one was found.
        /// Otherwise, a new Character will be created.

        void loadGame(const Character* character, const std::filesystem::path& filepath) override;
        ///< Load a saved game file belonging to the given character.

        Character* getCurrentCharacter() override;
        ///< @note May return null.

        CharacterIterator characterBegin() override;
        ///< Any call to SaveGame and getCurrentCharacter can invalidate the returned
        /// iterator.

        CharacterIterator characterEnd() override;

        void update(float duration);
    };
}

#endif
