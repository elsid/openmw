#include "imageencoder.hpp"

#include "image.hpp"

#include <components/debug/debuglog.hpp>

#include <osg/Image>
#include <osgDB/ReaderWriter>
#include <osgDB/Registry>

#include <sstream>

namespace SceneUtil
{
    ImageEncoder::ImageEncoder(Misc::Image&& image, std::string_view extension)
        : WorkItem(WorkItemPriority::High, WorkItemOnStop::Run)
        , mImage(std::move(image))
        , mExtension(extension)
    {
    }

    void ImageEncoder::doWork()
    {
        // Moved out, so the image is freed once it is encoded
        Misc::Image image = std::move(mImage);
        if (image.mData.empty())
            return;

        osgDB::ReaderWriter* readerwriter = osgDB::Registry::instance()->getReaderWriterForExtension(mExtension);
        if (!readerwriter)
        {
            Log(Debug::Error) << "Error: Can't encode an image: no " << mExtension << " readerwriter found";
            return;
        }

        std::ostringstream ostream;
        osgDB::ReaderWriter::WriteResult result = readerwriter->writeImage(*makeImageView(image), ostream);
        if (!result.success())
        {
            Log(Debug::Error) << "Error: Can't encode an image as " << mExtension << ": " << result.message()
                              << " code " << result.status();
            return;
        }

        const std::string_view data = ostream.view();
        mData.assign(data.begin(), data.end());
    }
}
