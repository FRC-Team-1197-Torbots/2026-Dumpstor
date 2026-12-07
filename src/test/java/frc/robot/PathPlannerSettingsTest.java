package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import com.pathplanner.lib.config.RobotConfig;
import frc.robot.generated.TunerConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class PathPlannerSettingsTest {

    @Test
    void pathPlannerSettingsMatchTunerConstantsGeometryAndSpeed() throws Exception {
        RobotConfig config = RobotConfig.fromGUISettings();
        assertNotNull(config);
        assertNotNull(config.moduleConfig);
        assertEquals(4, config.numModules);
        assertTrue(config.isHolonomic);

        assertEquals(
            TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
            config.moduleConfig.maxDriveVelocityMPS,
            0.05
        );
        assertEquals(
            TunerConstants.FrontLeft.WheelRadius,
            config.moduleConfig.wheelRadiusMeters,
            1e-4
        );
        assertEquals(
            TunerConstants.kDriveSupplyCurrentLimitAmps,
            config.moduleConfig.driveCurrentLimit,
            1e-4
        );

        Translation2d fl = config.moduleLocations[0];
        Translation2d fr = config.moduleLocations[1];
        Translation2d bl = config.moduleLocations[2];
        Translation2d br = config.moduleLocations[3];

        assertEquals(TunerConstants.FrontLeft.LocationX, fl.getX(), 1e-4);
        assertEquals(TunerConstants.FrontLeft.LocationY, fl.getY(), 1e-4);
        assertEquals(TunerConstants.FrontRight.LocationX, fr.getX(), 1e-4);
        assertEquals(TunerConstants.FrontRight.LocationY, fr.getY(), 1e-4);
        assertEquals(TunerConstants.BackLeft.LocationX, bl.getX(), 1e-4);
        assertEquals(TunerConstants.BackLeft.LocationY, bl.getY(), 1e-4);
        assertEquals(TunerConstants.BackRight.LocationX, br.getX(), 1e-4);
        assertEquals(TunerConstants.BackRight.LocationY, br.getY(), 1e-4);
        assertEquals(Meters.of(0.0508).in(Meters), config.moduleConfig.wheelRadiusMeters, 1e-4);
    }
}
