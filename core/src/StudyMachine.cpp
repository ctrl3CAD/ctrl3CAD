// The list of the studies of machine elements and the names their models bring.

#include "StudyMachine.h"

namespace ctrl3d::core {

std::vector<std::unique_ptr<SteelStudy>> machineStudies() {
    std::vector<std::unique_ptr<SteelStudy>> all;
    machine::addShaftStudies(all);
    machine::addJoiningStudies(all);
    machine::addMovingStudies(all);
    machine::addGuardStudies(all);
    machine::addConveyorStudies(all);
    return all;
}

namespace machine {

void addMachineTexts(std::vector<const char*>& names, std::vector<const char*>& notes) {
    static const char* const kNames[] = {
        FIELD("Clamping element %1"),
        FIELD("Arm"),
        FIELD("Barrel"),
        FIELD("Cap"),
        FIELD("Channel"),
        FIELD("Disc"),
        FIELD("Foot"),
        FIELD("Grip"),
        FIELD("Leaf"),
        FIELD("Leg"),
        FIELD("Plate"),
        FIELD("Sheet"),
        FIELD("Tube"),
        FIELD("Wires"),
        FIELD("Anchor M10 x 90"),
        FIELD("Belt"),
        FIELD("Belt conveyor"),
        FIELD("Bore"),
        FIELD("Chain conveyor"),
        FIELD("Chain wheel"),
        FIELD("Clamping element"),
        FIELD("Compression spring"),
        FIELD("Conveyor chain"),
        FIELD("Cross tie"),
        FIELD("Disc springs"),
        FIELD("Door %1"),
        FIELD("Door handle"),
        FIELD("Door hinge"),
        FIELD("Drive drum"),
        FIELD("Bottom cover"),
        FIELD("Head guard"),
        FIELD("Tail guard"),
        FIELD("Guard of the poly-V belts"),
        FIELD("Drive roller"),
        FIELD("Drive shaft"),
        FIELD("Fixing lug"),
        FIELD("Geared motor %1"),
        FIELD("Groove of an O-ring"),
        FIELD("Housing"),
        FIELD("Hub"),
        FIELD("Leg frame"),
        FIELD("Leg frame %1"),
        FIELD("Lower plate"),
        FIELD("Machine fence"),
        FIELD("O-ring"),
        FIELD("Panel %1"),
        FIELD("Parallel key"),
        FIELD("Pin"),
        FIELD("Piston"),
        FIELD("Piston rod"),
        FIELD("Pneumatic cylinder"),
        FIELD("Poly-V belt"),
        FIELD("Post"),
        FIELD("Preloaded bolt"),
        FIELD("Press fit"),
        FIELD("Rail"),
        FIELD("Return rail"),
        FIELD("Return roller"),
        FIELD("Rod"),
        FIELD("Roller"),
        FIELD("Roller conveyor"),
        FIELD("Rubber bushing"),
        FIELD("Shaft"),
        FIELD("Shaft disc"),
        FIELD("Shaft, workshop drawing"),
        FIELD("Side channel"),
        FIELD("Side channel, drive side"),
        FIELD("Sleeve"),
        FIELD("Slider bed"),
        FIELD("Spline"),
        FIELD("Splined shaft"),
        FIELD("Spring compressed"),
        FIELD("Spring preloaded"),
        FIELD("Spring without load"),
        FIELD("Tail drum"),
        FIELD("Tail shaft"),
        FIELD("Tapped part"),
        FIELD("Torque arm"),
        FIELD("Upper plate"),
        FIELD("Wires level %1"),
        FIELD("Wires upright %1"),
        FIELD("shaft"),
    };
    static const char* const kNotes[] = {
        FIELD("a load, a mass or a key lies off the shaft"),
        FIELD("the rod slides in the body by a joint: play its motion on the Motion tab"),
        FIELD("bearing A does not fit the shaft's diameter where it stands"),
        FIELD("bearing B does not fit the shaft's diameter where it stands"),
        FIELD("every force needs its place and its size both ways"),
        FIELD("every key needs its place and its length"),
        FIELD("every mass needs its place"),
        FIELD("every step needs its diameter and its length"),
        FIELD("install a maker's geared motors from the library to have one chosen and modelled: right-angle, hollow shaft"),
        FIELD("none of the installed geared motors has this bore, speed and torque: another shaft or drum"),
        FIELD("the bearings have to stand on the shaft, apart from each other"),
        FIELD("the chain does not close round these wheels"),
        FIELD("the doors are wider than the side they stand in"),
        FIELD("the drive shaft has to be 20, 25, 30, 35, 40, 45 or 50 mm"),
        FIELD("the drive shaft is too thick for the roller"),
        FIELD("the drum is too thin for its shaft"),
        FIELD("the geared motor's sizes are not complete"),
        FIELD("the hub is thinner than the element in it"),
        FIELD("the hub is too thin for a key"),
        FIELD("the hub is too thin for the splines"),
        FIELD("the lengths have to grow shorter: free, preloaded, compressed"),
        FIELD("the load lies too low for the frame: higher, or a smaller drum"),
        FIELD("the mean diameter has to be 4 to 20 times the wire"),
        FIELD("the plates are smaller than the bolt's washer"),
        FIELD("the ring is too thick for this diameter"),
        FIELD("the spring is longer pressed solid than without load"),
        FIELD("the spring is pressed solid before its shortest length"),
        FIELD("there is no chain of this pitch for the load"),
        FIELD("the rollers beside the drive meet the screws of its bearings: a wider pitch"),
        FIELD("there is no cylinder with so long a stroke in the toolbox"),
        FIELD("there is no key for a shaft so thin or so thick"),
        FIELD("there is no such cylinder"),
        FIELD("there is no such fit for this diameter, or the hub or the shaft is too thin"),
    };
    names.insert(names.end(), std::begin(kNames), std::end(kNames));
    notes.insert(notes.end(), std::begin(kNotes), std::end(kNotes));
}

}  // namespace machine
}  // namespace ctrl3d::core
