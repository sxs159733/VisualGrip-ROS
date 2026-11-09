import qbs

Product {
    name: "licenses"

    Group {
         name: "licenses"
         files: ["**/**"]
         excludeFiles: ["*.qbs"]
         qbs.install: true
         qbs.installDir: "Licenses/"
         qbs.installSourceBase: product.sourceDirectory
         condition: qbs.targetOS.contains("windows")
     }
}

