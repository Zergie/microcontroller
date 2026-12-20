result = []
for component in app.activeProduct.allComponents:
    if not any(word in component.name for word in ['Oberarm', 'Unterarm', 'Greiferbasis', 'Backe', 'Drehteller', 'Ritzel']):
        continue
    item = {'name': component.name, 'bodies': []}
    for body in component.bRepBodies:
        cylinders = []
        seen = set()
        for face in body.faces:
            geo = face.geometry
            if 'Cylinder' in geo.objectType:
                entry = {'origin_mm': [v * 10 for v in geo.origin.asArray()], 'axis': geo.axis.asArray(), 'radius_mm': geo.radius * 10}
                key = str(entry)
                if key not in seen:
                    seen.add(key)
                    cylinders.append(entry)
        item['bodies'].append({'name': body.name, 'bounds_mm': [[v * 10 for v in p.asArray()] for p in [body.boundingBox.minPoint, body.boundingBox.maxPoint]], 'cylinders': cylinders})
    result.append(item)
return result
