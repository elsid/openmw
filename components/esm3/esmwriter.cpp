#include "esmwriter.hpp"

#include <cassert>
#include <cstring>
#include <fstream>
#include <stdexcept>

#include <components/debug/debuglog.hpp>
#include <components/esm3/cellid.hpp>
#include <components/misc/notnullptr.hpp>
#include <components/toutf8/toutf8.hpp>

#include "formatversion.hpp"

namespace ESM
{
    namespace
    {
        template <class T>
        char* put(char* out, const T& value)
        {
            std::memcpy(out, &value, sizeof(T));
            return out + sizeof(T);
        }

        // The bytes WriteRefId writes for a RefId, computed first so that they are appended at once.
        template <bool sizedString>
        struct RefIdSize
        {
            std::size_t operator()(EmptyRefId /*v*/) const { return sizeof(RefIdType); }

            std::size_t operator()(StringRefId v) const
            {
                constexpr StringSizeType maxSize = std::numeric_limits<StringSizeType>::max();
                if (v.getValue().size() > maxSize)
                    throw std::runtime_error("RefId string size is too long: \"" + v.getValue().substr(0, 64)
                        + "<...>\" (" + std::to_string(v.getValue().size()) + " > " + std::to_string(maxSize) + ")");
                return sizeof(RefIdType) + (sizedString ? sizeof(StringSizeType) : 0) + v.getValue().size();
            }

            std::size_t operator()(FormId /*v*/) const { return sizeof(RefIdType) + sizeof(FormId); }

            std::size_t operator()(GeneratedRefId v) const { return sizeof(RefIdType) + sizeof(v.getValue()); }

            std::size_t operator()(IndexRefId v) const
            {
                return sizeof(RefIdType) + sizeof(v.getRecordType()) + sizeof(v.getValue());
            }

            std::size_t operator()(ESM3ExteriorCellRefId v) const
            {
                return sizeof(RefIdType) + sizeof(v.getX()) + sizeof(v.getY());
            }
        };

        template <bool sizedString>
        struct WriteRefId
        {
            char* mOut;

            void operator()(EmptyRefId /*v*/) const { put(mOut, RefIdType::Empty); }

            void operator()(StringRefId v) const
            {
                char* out = mOut;
                if constexpr (sizedString)
                {
                    out = put(out, RefIdType::SizedString);
                    out = put(out, static_cast<StringSizeType>(v.getValue().size()));
                }
                else
                    out = put(out, RefIdType::UnsizedString);
                std::memcpy(out, v.getValue().data(), v.getValue().size());
            }

            void operator()(FormId v) const { put(put(mOut, RefIdType::FormId), v); }

            void operator()(GeneratedRefId v) const { put(put(mOut, RefIdType::Generated), v.getValue()); }

            void operator()(IndexRefId v) const
            {
                put(put(put(mOut, RefIdType::Index), v.getRecordType()), v.getValue());
            }

            void operator()(ESM3ExteriorCellRefId v) const
            {
                put(put(put(mOut, RefIdType::ESM3ExteriorCell), v.getX()), v.getY());
            }
        };
    }

    ESMWriter::ESMWriter()
        : mRecords()
        , mStream(nullptr)
        , mHeaderPos()
        , mEncoder(nullptr)
        , mRecordCount(0)
        , mHeader()
    {
    }

    unsigned int ESMWriter::getVersion() const
    {
        return mHeader.mData.version.ui;
    }

    void ESMWriter::setVersion(unsigned int ver)
    {
        mHeader.mData.version.ui = ver;
    }

    void ESMWriter::setType(int type)
    {
        mHeader.mData.type = type;
    }

    void ESMWriter::setAuthor(std::string_view auth)
    {
        mHeader.mData.author = auth;
    }

    void ESMWriter::setDescription(std::string_view desc)
    {
        mHeader.mData.desc = desc;
    }

    void ESMWriter::setRecordCount(int count)
    {
        mHeader.mData.records = count;
    }

    void ESMWriter::setFormatVersion(FormatVersion value)
    {
        mHeader.mFormatVersion = value;
    }

    void ESMWriter::clearMaster()
    {
        mHeader.mMaster.clear();
    }

    void ESMWriter::addMaster(std::string_view name, uint64_t size)
    {
        Header::MasterData d;
        d.name = name;
        d.size = size;
        mHeader.mMaster.push_back(std::move(d));
    }

    void ESMWriter::save(std::ostream& file)
    {
        mRecordCount = 0;
        mRecords.clear();
        mBuffer.clear();
        mStream = &file;

        startRecord("TES3", 0);

        mHeader.save(*this);

        endRecord("TES3");
    }

    void ESMWriter::close()
    {
        if (!mRecords.empty())
            throw std::runtime_error("Unclosed record remaining");
    }

    void ESMWriter::startRecord(NAME name, uint32_t flags)
    {
        mRecordCount++;

        // Opened before the header is written: without an open record write() goes straight to the stream.
        const std::size_t sizeOffset = mBuffer.size() + NAME::sCapacity;
        mRecords.push_back({ name, sizeOffset, sizeOffset + 3 * sizeof(uint32_t) });
        writeName(name);
        writeT<uint32_t>(0); // Size goes here
        writeT<uint32_t>(0); // Unused header?
        writeT(flags);
    }

    void ESMWriter::startRecord(uint32_t name, uint32_t flags)
    {
        startRecord(NAME(name), flags);
    }

    void ESMWriter::startSubRecord(NAME name)
    {
        // Sub-record hierarchies are not properly supported in ESMReader. This should be fixed later.
        assert(mRecords.size() <= 1);

        // Opened before the header is written, as in startRecord.
        const std::size_t sizeOffset = mBuffer.size() + NAME::sCapacity;
        mRecords.push_back({ name, sizeOffset, sizeOffset + sizeof(uint32_t) });
        writeName(name);
        writeT<uint32_t>(0); // Size goes here
    }

    void ESMWriter::endRecord(NAME name)
    {
        const RecordData rec = mRecords.back();
        assert(rec.mName == name);
        mRecords.pop_back();

        const uint32_t size = static_cast<uint32_t>(mBuffer.size() - rec.mDataOffset);
        std::memcpy(mBuffer.data() + rec.mSizeOffset, &size, sizeof(size));

        if (mRecords.empty())
        {
            mStream->write(mBuffer.data(), static_cast<std::streamsize>(mBuffer.size()));
            mBuffer.clear();
        }
    }

    void ESMWriter::endRecord(uint32_t name)
    {
        endRecord(NAME(name));
    }

    void ESMWriter::writeHNString(NAME name, std::string_view data)
    {
        startSubRecord(name);
        writeHString(data);
        endRecord(name);
    }

    void ESMWriter::writeHNString(NAME name, std::string_view data, size_t size)
    {
        assert(data.size() <= size);
        startSubRecord(name);
        writeHString(data);

        if (data.size() < size)
        {
            for (size_t i = data.size(); i < size; ++i)
                write("\0", 1);
        }

        endRecord(name);
    }

    void ESMWriter::writeHNRefId(NAME name, RefId value)
    {
        if (mHeader.mFormatVersion > MaxStringRefIdFormatVersion)
        {
            const std::size_t size = visit(RefIdSize<false>(), value);
            if (char* const out = appendSubRecord(name, size))
            {
                visit(WriteRefId<false>{ out }, value);
                return;
            }
        }
        startSubRecord(name);
        writeHRefId(value);
        endRecord(name);
    }

    void ESMWriter::writeHNRefId(NAME name, RefId value, std::size_t size)
    {
        if (mHeader.mFormatVersion <= MaxStringRefIdFormatVersion)
            return writeHNString(name, value.getRefIdString(), size);
        writeHNRefId(name, value);
    }

    void ESMWriter::writeCellId(const ESM::RefId& cellId)
    {
        if (mHeader.mFormatVersion <= ESM::MaxUseEsmCellIdFormatVersion)
        {
            ESM::CellId generatedCellid = ESM::CellId::extractFromRefId(cellId);
            generatedCellid.save(*this);
        }
        else
            writeHNRefId("NAME", cellId);
    }

    void ESMWriter::writeMaybeFixedSizeString(const std::string& data, std::size_t size)
    {
        std::string string;
        if (!data.empty())
            string = mEncoder ? mEncoder->getLegacyEnc(data) : data;
        if (mHeader.mFormatVersion <= MaxLimitedSizeStringsFormatVersion)
        {
            if (string.size() > size)
                throw std::runtime_error("Fixed string data is too long: \"" + string + "\" ("
                    + std::to_string(string.size()) + " > " + std::to_string(size) + ")");
            string.resize(size);
        }
        else
        {
            constexpr StringSizeType maxSize = std::numeric_limits<StringSizeType>::max();
            if (string.size() > maxSize)
                throw std::runtime_error("String size is too long: \"" + string.substr(0, 64) + "<...>\" ("
                    + std::to_string(string.size()) + " > " + std::to_string(maxSize) + ")");
            writeT(static_cast<StringSizeType>(string.size()));
        }
        write(string.c_str(), string.size());
    }

    void ESMWriter::writeHString(std::string_view data)
    {
        if (data.empty())
            write("\0", 1);
        else
        {
            // Convert to UTF8 and return
            const std::string_view string = mEncoder != nullptr ? mEncoder->getLegacyEnc(data) : data;

            write(string.data(), string.size());
        }
    }

    void ESMWriter::writeHCString(std::string_view data)
    {
        writeHString(data);
        if (data.size() > 0 && data[data.size() - 1] != '\0')
            write("\0", 1);
    }

    void ESMWriter::writeMaybeFixedSizeRefId(RefId value, std::size_t size)
    {
        if (mHeader.mFormatVersion <= MaxStringRefIdFormatVersion)
            return writeMaybeFixedSizeString(value.getRefIdString(), size);
        writeRefId<true>(value);
    }

    void ESMWriter::writeHRefId(RefId value)
    {
        if (mHeader.mFormatVersion <= MaxStringRefIdFormatVersion)
            return writeHString(value.getRefIdString());
        writeRefId(value);
    }

    void ESMWriter::writeHCRefId(RefId value)
    {
        if (mHeader.mFormatVersion <= MaxStringRefIdFormatVersion)
            return writeHCString(value.getRefIdString());
        writeRefId(value);
    }

    template <bool sizedString>
    void ESMWriter::writeRefId(RefId value)
    {
        const std::size_t size = visit(RefIdSize<sizedString>(), value);
        if (!mRecords.empty())
        {
            const std::size_t offset = mBuffer.size();
            mBuffer.resize(offset + size);
            visit(WriteRefId<sizedString>{ mBuffer.data() + offset }, value);
            return;
        }
        std::vector<char> bytes(size);
        visit(WriteRefId<sizedString>{ bytes.data() }, value);
        write(bytes.data(), size);
    }

    void ESMWriter::writeName(NAME name)
    {
        write(name.mData, NAME::sCapacity);
    }

    void ESMWriter::write(const char* data, size_t size)
    {
        if (mRecords.empty())
            mStream->write(data, size);
        else
            mBuffer.insert(mBuffer.end(), data, data + size);
    }

    char* ESMWriter::appendSubRecord(NAME name, std::size_t size)
    {
        if (mRecords.empty())
            return nullptr;
        const uint32_t size32 = static_cast<uint32_t>(size);
        const std::size_t offset = mBuffer.size();
        mBuffer.resize(offset + NAME::sCapacity + sizeof(size32) + size);
        char* const out = mBuffer.data() + offset;
        std::memcpy(out, name.mData, NAME::sCapacity);
        std::memcpy(out + NAME::sCapacity, &size32, sizeof(size32));
        return out + NAME::sCapacity + sizeof(size32);
    }

    void ESMWriter::writeSubRecord(NAME name, const char* data, std::size_t size)
    {
        if (char* const out = appendSubRecord(name, size))
        {
            std::memcpy(out, data, size);
            return;
        }
        startSubRecord(name);
        write(data, size);
        endRecord(name);
    }

    void ESMWriter::writeFormId(const FormId& formId, bool wide, NAME tag)
    {
        if (wide)
            writeHNT(tag, formId, 8);
        else
            writeHNT(tag, formId.toUint32(), 4);
    }

    void ESMWriter::setEncoder(ToUTF8::Utf8Encoder* encoder)
    {
        mEncoder = encoder;
    }
}
