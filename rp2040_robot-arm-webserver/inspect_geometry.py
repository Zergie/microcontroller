import math

def read(obj, name):
    try:
        value = getattr(obj, name)
        if hasattr(value, 'asArray'):
            return value.asArray()
        return value
    except Exception as error:
        return {'error': str(error)}

result = {'document': app.activeDocument.name, 'units': 'Fusion native: cm, radians', 'joints': [], 'occurrences': []}
for component in app.activeProduct.allComponents:
    for joint in component.joints:
        item = {'name': joint.name, 'component': component.name}
        for name in ['geometryOrOriginOne', 'geometryOrOriginTwo']:
            geometry = read(joint, name)
            if isinstance(geometry, dict) or geometry is None:
                item[name] = geometry
            else:
                item[name] = {key: read(geometry, key) for key in ['origin', 'primaryAxisVector', 'secondaryAxisVector', 'thirdAxisVector']}
        motion = joint.jointMotion
        item['motion'] = {key: read(motion, key) for key in ['rotationValue', 'rotationAxisVector']}
        limits = motion.rotationLimits
        item['limits'] = {key: read(limits, key) for key in ['isMinimumValueEnabled', 'minimumValue', 'isMaximumValueEnabled', 'maximumValue']}
        for name in ['occurrenceOne', 'occurrenceTwo']:
            occurrence = read(joint, name)
            item[name] = occurrence.fullPathName if occurrence else None
        result['joints'].append(item)
for occurrence in app.activeProduct.rootComponent.allOccurrences:
    if any(word in occurrence.component.name for word in ['Oberarm', 'Unterarm', 'Greiferbasis', 'Drehteller', 'Standfuss', 'SG90 Servo']):
        result['occurrences'].append({'name': occurrence.fullPathName, 'transform': occurrence.transform2.asArray(), 'bounds': [occurrence.boundingBox.minPoint.asArray(), occurrence.boundingBox.maxPoint.asArray()]})
return result
