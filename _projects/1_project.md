---
layout: page
title: APP Controlled 3D Dance Cube
description: We project the 3D form of a person from the live video feed of an Android app into a 8x8x8 LED cube.
img: assets/img/391workflow.PNG
importance: 4
category: software engineering
related_publications:
---

This project includes a 3D 8x8x8 LED cube, connnected and controlled via WIFI by an app. Additionally, besides lighting up cool moving animations in the LED cube, there is an function to use the camera on the phone with a local ML model that does pose eatimation to project the real-time moving shape of the person in the camera frame into the cube in 3D.

<div class="row mt-3">
    <div class="col-sm">
        {% include figure.html path="assets/img/dancecube.png" title="3D Dance Cube hardware" class="img-fluid rounded z-depth-1" %}
    </div>
</div>

<div class="row mt-3">
    <div class="col-sm">
        {% include figure.html path="assets/img/UI.png" title="Android App UI" class="img-fluid rounded z-depth-1" %}
    </div>
</div>

<div class="row mt-3">
    <div class="col-sm">
        {% include figure.html path="assets/img/391ex.PNG" title="App and LED Cube Demo" class="img-fluid rounded z-depth-1" %}
    </div>
</div>

<div class="row mt-4 mb-3">
    <div class="col-sm">
        <video class="project-video rounded z-depth-1" controls playsinline preload="metadata">
            <source src="{{ site.baseurl }}/assets/video/41video.webm" type="video/webm">
            Your browser does not support the video tag.
        </video>
    </div>
</div>
