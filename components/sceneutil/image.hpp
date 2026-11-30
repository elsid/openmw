#ifndef OPENMW_COMPONENTS_SCENEUTIL_IMAGE_H
#define OPENMW_COMPONENTS_SCENEUTIL_IMAGE_H

#include <components/misc/image.hpp>

#include <osg/ref_ptr>

namespace osg
{
    class Image;
}

namespace SceneUtil
{
    // Copies a 2D image of unsigned bytes in the RGB or RGBA format, throws for any other image
    Misc::Image copyImage(const osg::Image& image);

    // The result refers to the data of the image, so it must not outlive it
    osg::ref_ptr<osg::Image> makeImageView(Misc::Image& image);
}

#endif
