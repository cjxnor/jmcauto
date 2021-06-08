import * as THREE from "three";
import "imports-loader?THREE=three!three/examples/js/controls/OrbitControls.js";

import routingPointPin from "assets/images/routing/pin.png";

import PARAMETERS from "store/config/parameters.yml";
import STORE from "store";
import WS from "store/websocket";
import { drawImage } from "utils/draw";
import { comparer } from "mobx";

export default class RoutingEditor {
    constructor() {
        this.routePoints = [];
        this.inEditingMode = false;
    }

    isInEditingMode() {
        return this.inEditingMode;
    }

    enableEditingMode(camera, adc) {
        this.inEditingMode = true;

        const pov = "Map";
        camera.fov = PARAMETERS.camera[pov].fov;
        camera.near = PARAMETERS.camera[pov].near;
        camera.far = PARAMETERS.camera[pov].far;

        camera.updateProjectionMatrix();
        WS.requestMapElementIdsByRadius(this.EDITING_MAP_RADIUS);
    }

    disableEditingMode(scene) {
        this.inEditingMode = false;
        this.removeAllRoutePoints(scene);
    }

    addRoutingPoint(point, coordinates, scene) {
        console.log("your scene is: ");
        console.log(scene);
        console.log("your point is: ");
        console.log(point);
        console.log("your coordinates is: ");
        console.log(coordinates);
        const offsetPoint = coordinates.applyOffset({x:point.x, y:point.y});
        const pointMesh = drawImage(routingPointPin, 3.5, 3.5, offsetPoint.x, offsetPoint.y, 0.3);
        this.routePoints.push(pointMesh);
        scene.add(pointMesh);
    }

    removeLastRoutingPoint(scene) {
        const lastPoint = this.routePoints.pop();
        if (lastPoint) {
            scene.remove(lastPoint);
            if (lastPoint.geometry) {
                lastPoint.geometry.dispose();
            }
            if (lastPoint.material) {
                lastPoint.material.dispose();
            }
        }
    }

    removeAllRoutePoints(scene) {
        this.routePoints.forEach((object) => {
            scene.remove(object);
            if (object.geometry) {
                object.geometry.dispose();
            }
            if (object.material) {
                object.material.dispose();
            }
        });
        this.routePoints = [];
    }

    sendRoutingRequest(carOffsetPosition, coordinates) {
        console.log("your carOffsetPosition is: ");
        console.log(carOffsetPosition);
        console.log("your coordinates is: ");
        console.log(coordinates);
        console.log("your routePoints is: ");
        console.log(this.routePoints);
        if (this.routePoints.length === 0) {
            alert("Please provide at least an end point.");
            return false;
        }

        const points = this.routePoints.map((object) => {
            object.position.z = 0;
            return coordinates.applyOffset(object.position, true);
        });
        console.log("your points is: ");
        console.log(points);

        const start    = (points.length > 1) ? points[0]
                         : coordinates.applyOffset(carOffsetPosition, true);
        const end      = points[points.length-1];
        const waypoint = (points.length > 1) ? points.slice(1,-1) : [];
        console.log("your points[0] is: ");
        console.log(points[0]);
        console.log("your start is: ");
        console.log(start);
        console.log("your waypoint is: ");
        console.log(waypoint);
        console.log("your end is: ");
        console.log(end);
        WS.requestRoute(start, waypoint, end);
        return true;
    }

    sendSummonRequest(carOffsetPosition, coordinates) {
        /*console.log("your carOffsetPosition is: ");
        console.log(carOffsetPosition);
        console.log("your coordinates is: ");
        console.log(coordinates);
        console.log("your routePoints is: ");
        console.log(this.routePoints);*/
        if (this.routePoints.length === 0) {
            alert("Please provide an end point.");
            return false;
        }

        const points = this.routePoints.map((object) => {
            object.position.z = 0;
            return coordinates.applyOffset(object.position, true);
        });
        /*console.log("your points is: ");
        console.log(points);*/

        const start    = coordinates.applyOffset(carOffsetPosition, true);
        const waypoint = [];
        const end      = points[points.length-1];
        /*console.log("your points[0] is: ");
        console.log(points[0]);
        console.log("your start is: ");
        console.log(start);
        console.log("your waypoint is: ");
        console.log(waypoint);
        console.log("your end is: ");
        console.log(end);*/
        console.log("success!!!");
        //WS.requestRoute(start, waypoint, end);
        WS.requestSummon(start, end);
        return true;
    }
}

RoutingEditor.prototype.EDITING_MAP_RADIUS = 1500; //meters
