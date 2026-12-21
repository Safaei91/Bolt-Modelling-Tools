"""
hsbolt - finite element modeling of European HR and HV high-strength steel
bolts under tension and bending.

    material      stress-strain law of the steel, force-deformation law of the
                  threads, and the tables Abaqus needs
    fracture      ductile fracture: exact and approximate reference strain
    imperfection  geometric imperfection that starts necking in reduced models
    calibration   calibration of the material and of the threads
    calibrated    geometry and calibrated values (tables of the paper)
    testdata      reading and cleaning of test curves
    abaqus        runs the Abaqus coupon and bolt models
    plotting      common figure style

Units are N, mm and MPa everywhere.
"""
__version__ = "1.0.0"
