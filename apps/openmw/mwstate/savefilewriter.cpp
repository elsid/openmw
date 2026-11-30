#include "savefilewriter.hpp"

#include <components/debug/debuglog.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/files/conversion.hpp>
#include <components/sceneutil/imageencoder.hpp>

#include <cerrno>
#include <format>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <system_error>

namespace MWState
{
    namespace
    {
        void removeFile(const std::filesystem::path& path)
        {
            std::error_code ec;
            std::filesystem::remove(path, ec);
            if (ec)
                Log(Debug::Warning) << "Failed to remove '" << Files::pathToUnicodeString(path)
                                    << "': " << ec.message();
        }

        struct RemoveFile
        {
            void operator()(const std::filesystem::path* path) const { removeFile(*path); }
        };

        // Removes the file unless released
        using TemporaryFile = std::unique_ptr<const std::filesystem::path, RemoveFile>;

        bool writeInChunks(std::ostream& stream, std::string_view data)
        {
            // MSVC copies a streambuf byte by byte, and one huge write can be slow on Windows, so write in chunks
            constexpr std::size_t chunkSize = 256 * 1024;
            for (std::size_t offset = 0; offset < data.size(); offset += chunkSize)
            {
                const std::string_view chunk = data.substr(offset, chunkSize);
                if (!stream.write(chunk.data(), static_cast<std::streamsize>(chunk.size())))
                    return false;
            }
            return true;
        }

        template <class T>
        std::string_view writeRecord(const T& record, const std::filesystem::path& savePath, std::ostringstream& stream)
        {
            ESM::ESMWriter writer;
            writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
            // ESMWriter writes records after a header; only the record is needed
            writer.save(stream);
            const std::streamoff headerSize = stream.tellp();
            writer.startRecord(T::sRecordId);
            record.save(writer);
            writer.endRecord(T::sRecordId);
            writer.close();

            if (stream.fail() || headerSize < 0)
                throw std::runtime_error(std::format("Failed to write the {} record of '{}'",
                    ESM::NAME(T::sRecordId).toStringView(), Files::pathToUnicodeString(savePath)));

            return stream.view().substr(static_cast<std::size_t>(headerSize));
        }

        // Returns the saved game header with the screenshot
        ESM::SavedGame writeSaveFile(SaveFile file, const std::atomic_bool& cancelled)
        {
            const auto start = std::chrono::steady_clock::now();

            file.mProfile.mScreenshot = file.mScreenshot->takeData();
            file.mGlobalMap.mImageData = file.mGlobalMapImage->takeData();

            std::ostringstream profileStream;
            const std::string_view profileRecord = writeRecord(file.mProfile, file.mPath, profileStream);
            std::ostringstream globalMapStream;
            const std::string_view globalMapRecord = writeRecord(file.mGlobalMap, file.mPath, globalMapStream);
            const std::string_view records = file.mRecords;
            const std::string_view parts[] = {
                records.substr(0, file.mProfileOffset),
                profileRecord,
                records.substr(file.mProfileOffset, file.mGlobalMapOffset - file.mProfileOffset),
                globalMapRecord,
                records.substr(file.mGlobalMapOffset),
            };

            // Write to a temporary file first, so that a failed write doesn't trash the old save. The saves are written
            // one at a time, so two of them never write this file at the same time.
            // The directory of a character is removed when its first save fails
            std::filesystem::create_directories(file.mPath.parent_path());
            const std::filesystem::path temporaryPath = file.mPath.parent_path() / "saving.tmp";
            TemporaryFile temporaryFile(&temporaryPath);
            std::ofstream filestream(temporaryPath, std::ios::binary);

            if (filestream.fail())
                throw std::runtime_error(std::format("Failed to open '{}' for writing: {}",
                    Files::pathToUnicodeString(temporaryPath), std::generic_category().message(errno)));

            for (const std::string_view part : parts)
                if (!writeInChunks(filestream, part))
                    throw std::runtime_error(std::format("Failed to write '{}': {}",
                        Files::pathToUnicodeString(temporaryPath), std::generic_category().message(errno)));

            filestream.close();

            if (filestream.fail())
                throw std::runtime_error(std::format("Failed to write '{}': {}",
                    Files::pathToUnicodeString(temporaryPath), std::generic_category().message(errno)));

            std::filesystem::rename(temporaryPath, file.mPath);
            temporaryFile.release();

            // The save was deleted while it was written
            if (cancelled)
            {
                removeFile(file.mPath);
                return std::move(file.mProfile);
            }

            const auto finish = std::chrono::steady_clock::now();

            Log(Debug::Info)
                << '\'' << file.mProfile.mDescription << "' is written to the file in "
                << std::chrono::duration_cast<std::chrono::duration<float, std::milli>>(finish - start).count()
                << "ms, complete "
                << std::chrono::duration_cast<std::chrono::duration<float, std::milli>>(finish - file.mRequestTime)
                       .count()
                << "ms after the request";

            return std::move(file.mProfile);
        }
    }

    SaveFileWriter::SaveFileWriter(SaveFile&& file)
        : SceneUtil::WorkItem(SceneUtil::WorkItemPriority::High, SceneUtil::WorkItemOnStop::Run)
        , mFile(std::move(file))
    {
    }

    void SaveFileWriter::doWork()
    {
        // Moved out, so the buffers are freed as soon as the file is written or the save is cancelled
        SaveFile file = std::move(mFile);

        if (mCancelled)
            return;

        const std::string description = file.mProfile.mDescription;

        try
        {
            mProfile = writeSaveFile(std::move(file), mCancelled);
        }
        catch (const std::exception& e)
        {
            mError = e.what();
        }
        catch (...)
        {
            mError = "unknown error";
        }

        if (mError.has_value())
            Log(Debug::Error) << std::format("Failed to save game '{}': {}", description, *mError);
    }
}
