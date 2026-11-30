#include "apps/openmw/mwstate/quicksavemanager.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <optional>
#include <string>

namespace MWState
{
    namespace
    {
        using namespace testing;

        Slot makeSlot(const std::filesystem::path& path, const std::string& description, int age)
        {
            Slot slot;
            slot.mPath = path;
            slot.mProfile.mDescription = description;
            slot.mTimeStamp = std::filesystem::file_time_type() + std::chrono::hours(100 - age);
            return slot;
        }

        TEST(MWStateQuickSaveManagerTest, getNextQuickSavePathShouldReturnNothingWithFewerSavesThanMax)
        {
            std::string name = "Quicksave";
            QuickSaveManager manager(name, 2);
            const Slot slot = makeSlot("Quicksave.omwsave", name, 1);
            manager.visitSave(&slot);

            EXPECT_EQ(manager.getNextQuickSavePath(), std::nullopt);
        }

        TEST(MWStateQuickSaveManagerTest, getNextQuickSavePathShouldReturnOldestSlotWithMaxSaves)
        {
            std::string name = "Quicksave";
            QuickSaveManager manager(name, 2);
            const Slot newer = makeSlot("Quicksave.omwsave", name, 1);
            const Slot older = makeSlot("Quicksave - 1.omwsave", name, 2);
            manager.visitSave(&newer);
            manager.visitSave(&older);

            EXPECT_EQ(manager.getNextQuickSavePath(), std::filesystem::path("Quicksave - 1.omwsave"));
        }

        TEST(MWStateQuickSaveManagerTest, getNextQuickSavePathShouldIgnoreOtherDescriptions)
        {
            std::string name = "Quicksave";
            QuickSaveManager manager(name, 1);
            const Slot slot = makeSlot("Autosave.omwsave", "Autosave", 1);
            manager.visitSave(&slot);
            manager.visitPendingSave("Autosave", "Autosave - 1.omwsave");

            EXPECT_EQ(manager.getNextQuickSavePath(), std::nullopt);
        }

        TEST(MWStateQuickSaveManagerTest, getNextQuickSavePathShouldReturnPendingSaveWhenItIsTheOnlySave)
        {
            std::string name = "Quicksave";
            QuickSaveManager manager(name, 1);
            manager.visitPendingSave(name, "Quicksave.omwsave");

            EXPECT_EQ(manager.getNextQuickSavePath(), std::filesystem::path("Quicksave.omwsave"));
        }

        TEST(MWStateQuickSaveManagerTest, getNextQuickSavePathShouldPreferSlotToPendingSave)
        {
            std::string name = "Quicksave";
            QuickSaveManager manager(name, 2);
            const Slot slot = makeSlot("Quicksave.omwsave", name, 1);
            manager.visitSave(&slot);
            manager.visitPendingSave(name, "Quicksave - 1.omwsave");

            EXPECT_EQ(manager.getNextQuickSavePath(), std::filesystem::path("Quicksave.omwsave"));
        }

        TEST(MWStateQuickSaveManagerTest, getNextQuickSavePathShouldSkipSlotOverwrittenByPendingSave)
        {
            std::string name = "Quicksave";
            QuickSaveManager manager(name, 2);
            const Slot newer = makeSlot("Quicksave.omwsave", name, 1);
            const Slot older = makeSlot("Quicksave - 1.omwsave", name, 2);
            manager.visitSave(&newer);
            manager.visitSave(&older);
            manager.visitPendingSave(name, "Quicksave - 1.omwsave");

            EXPECT_EQ(manager.getNextQuickSavePath(), std::filesystem::path("Quicksave.omwsave"));
        }
    }
}
