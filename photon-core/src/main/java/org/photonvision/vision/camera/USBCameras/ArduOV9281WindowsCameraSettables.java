/*
 * Copyright (C) Photon Vision.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

package org.photonvision.vision.camera.USBCameras;

import org.photonvision.common.configuration.CameraConfiguration;
import org.wpilib.vision.camera.UsbCamera;
import org.wpilib.vision.camera.VideoException;

/*
 * Windows-specific controls for the Arducam OV9281. On Windows, cscore exposes exposure as
 * raw_Exposure in DirectShow's log2-seconds units (-13..-1) and has no auto exposure property, so
 * the Linux 1..500 microsecond limits are all out of range. Use cscore's percentage-based
 * exposure API instead, which also sets the manual/auto flag.
 *
 * This camera also only applies a control write when the next write arrives, so every setter
 * writes twice to make the new value take effect immediately.
 */
public class ArduOV9281WindowsCameraSettables extends GenericUSBCameraSettables {
    public ArduOV9281WindowsCameraSettables(CameraConfiguration configuration, UsbCamera camera) {
        super(configuration, camera);
    }

    @Override
    protected void setUpExposureProperties() {
        autoExposureProp = null; // Not Used
        exposureAbsProp = null; // Not Used

        // cscore maps 0..100 linearly onto the driver's raw exposure range
        this.minExposure = 0;
        this.maxExposure = 100;
    }

    @Override
    public void setExposureRaw(double exposureRaw) {
        if (exposureRaw >= 0.0) {
            try {
                int propVal = (int) Math.clamp(exposureRaw, minExposure, maxExposure);
                logger.debug("Setting manual exposure to " + propVal + "%");
                camera.setExposureManual(propVal);
                camera.setExposureManual(propVal);
                this.lastExposureRaw = exposureRaw;
            } catch (VideoException e) {
                logger.error("Failed to set camera exposure!", e);
            }
        }
    }

    @Override
    public void setGain(int gain) {
        // Windows names it raw_Gain (0..100, same as our slider) rather than V4L's "gain"
        softSet("raw_Gain", gain);
        softSet("raw_Gain", gain);
    }

    @Override
    public void setBrightness(int brightness) {
        super.setBrightness(brightness);
        super.setBrightness(brightness);
    }

    @Override
    public void setContrast(int contrast) {
        super.setContrast(contrast);
        super.setContrast(contrast);
    }

    @Override
    public void setGamma(int gamma) {
        super.setGamma(gamma);
        super.setGamma(gamma);
    }

    @Override
    public void setAutoExposure(boolean cameraAutoExposure) {
        logger.debug("Setting auto exposure to " + cameraAutoExposure);

        try {
            if (!cameraAutoExposure) {
                // Most cameras leave exposure at the last value from their AE algorithm.
                // Set it back to the exposure slider value
                setExposureRaw(this.lastExposureRaw);
            } else {
                camera.setExposureAuto();
                camera.setExposureAuto();
            }
        } catch (VideoException e) {
            logger.error("Failed to set camera auto exposure!", e);
        }
    }
}
