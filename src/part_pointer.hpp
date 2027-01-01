#pragma once

// A cube or prop occludes any stock behind it. Never recast the ray
// through the first visible surface to find something editable.
inline void Application::partPointer(int hit){
 if(map.stepPartBrush(scene,hit,input.click,input.hold))mapChanged();
 else if(input.click&&hit>=0&&scene.form[hit]!=CUBOID)
  notify("Выберите брус или деталь каркаса");
 else if(map.partCount)mapHover=hit;
}
